mod common;
use common::Sparse;
use fatfs::{
    BlockDevice, Error,
    fat::Fat,
    format::{self, Options},
};

#[test]
fn fragmented_image_writes_survive_remount_without_touching_other_files() {
    for fat16 in [true, false] {
        let mut disk = Sparse::new(if fat16 { 32768 } else { 131072 });
        format::format(
            &mut disk,
            &Options {
                fat16,
                spc: 1,
                ..Options::for_size(131072)
            },
        )
        .unwrap();
        let map;
        {
            let mut fs = Fat::mount(&mut disk).unwrap();
            fs.write("radio.sd", &[1; 512]).unwrap();
            fs.write("keep.txt", &[42; 700]).unwrap();
            fs.append("radio.sd", &[2; 1024]).unwrap();
            fs.write("other.txt", &[43; 700]).unwrap();
            fs.append("radio.sd", &[3; 512]).unwrap();
            assert!(matches!(
                fs.sector_file("radio.sd").unwrap().into_fixed::<1>(),
                Err(Error::Unsupported)
            ));
            map = fs
                .sector_file("radio.sd")
                .unwrap()
                .into_fixed::<16>()
                .unwrap();
            assert_eq!(map.sectors(), 4);
            assert!(map.writable());
        }
        map.write(&mut disk, 1, &[99; 1024]).unwrap();
        let mut b = [0; 2048];
        map.read(&mut disk, 0, &mut b).unwrap();
        assert_eq!(b[..512], [1; 512]);
        assert_eq!(b[512..1536], [99; 1024]);
        assert_eq!(b[1536..], [3; 512]);
        assert_eq!(map.write(&mut disk, 4, &[0; 512]), Err(Error::Io));
        assert_eq!(map.write(&mut disk, u64::MAX, &[0; 512]), Err(Error::Io));
        assert_eq!(map.read(&mut disk, 0, &mut [0; 513]), Err(Error::Io));
        disk.flush().unwrap();
        let mut fs = Fat::mount(&mut disk).unwrap();
        let mut got = [0; 2048];
        assert_eq!(fs.read_at("radio.sd", 0, &mut got).unwrap(), 2048);
        assert_eq!(got, b);
        assert_eq!(fs.read_at("keep.txt", 0, &mut got).unwrap(), 700);
        assert_eq!(got[..700], [42; 700]);
        assert_eq!(fs.read_at("other.txt", 0, &mut got).unwrap(), 700);
        assert_eq!(got[..700], [43; 700]);
        fs.write("empty", &[]).unwrap();
        fs.write("unaligned", &[0; 513]).unwrap();
        assert!(matches!(fs.sector_file("empty"), Err(Error::Invalid)));
        assert!(matches!(fs.sector_file("unaligned"), Err(Error::Invalid)));
    }
}
