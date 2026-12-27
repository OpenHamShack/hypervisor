//! Local output-path guard shared with the desktop writer.
use crate::{Code, Result, err};
use std::{
    fs,
    path::{Path, PathBuf},
};
fn io(e: std::io::Error) -> crate::Error {
    err(Code::E_PARAMETER, e.to_string())
}
pub fn guard(path: &Path) -> Result<PathBuf> {
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let parent = fs::canonicalize(parent).map_err(io)?;
    let name = path
        .file_name()
        .ok_or_else(|| err(Code::E_OUTPUT_PATH, "output needs a file name"))?;
    let out = parent.join(name);
    for ancestor in parent.ancestors() {
        let metadata = ancestor.join(".git");
        // Some managed workspaces mount empty .git placeholders outside a
        // checkout. A repository has HEAD, or a worktree's .git pointer file.
        if metadata.is_file() || metadata.join("HEAD").is_file() {
            let rel = out.strip_prefix(ancestor).unwrap();
            let first = rel.components().next().unwrap().as_os_str();
            if first != "private" && first != "scratch" {
                return Err(err(
                    Code::E_OUTPUT_PATH,
                    "firmware, manifests and diffs must be in private/ or scratch/, or outside a repository",
                ));
            }
            break;
        }
    }
    // Never follow a final symlink or overwrite an existing stock/output file.
    if out.symlink_metadata().is_ok() {
        return Err(err(
            Code::E_OUTPUT_PATH,
            "destination already exists; choose a new name",
        ));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::guard;
    use crate::Code;
    use std::{fs, path::PathBuf};

    // A throwaway repository under the system temp directory. On macOS that
    // is /var/folders/..., where /var is a symlink to /private/var, so the
    // guard sees a path whose canonical form gains a leading "private"
    // component. That must neither be mistaken for the repository's private/
    // directory nor stop the repository being found.
    fn repo(tag: &str) -> PathBuf {
        let root = std::env::temp_dir().join(format!("fwmod-guard-{tag}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        for dir in [".git", "tasks", "private", "scratch"] {
            fs::create_dir_all(root.join(dir)).unwrap();
        }
        fs::write(root.join(".git/HEAD"), "ref: refs/heads/main\n").unwrap();
        root
    }

    #[test]
    fn refuses_repository_paths_whether_spelled_through_a_symlink_or_canonically() {
        let root = repo("refuse");
        let canonical = fs::canonicalize(&root).unwrap();
        for base in [&root, &canonical] {
            let e = guard(&base.join("tasks/out.dat")).unwrap_err();
            assert_eq!(e.code, Code::E_OUTPUT_PATH, "{}", base.display());
            // The repository root itself is not private storage either.
            let e = guard(&base.join("out.dat")).unwrap_err();
            assert_eq!(e.code, Code::E_OUTPUT_PATH, "{}", base.display());
        }
        fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn accepts_private_and_scratch_and_returns_the_canonical_path() {
        let root = repo("accept");
        let canonical = fs::canonicalize(&root).unwrap();
        for dir in ["private", "scratch"] {
            let out = guard(&root.join(dir).join("out.dat")).unwrap();
            assert_eq!(out, canonical.join(dir).join("out.dat"));
        }
        fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn a_worktree_pointer_file_marks_a_repository_too() {
        let root = repo("worktree");
        fs::remove_dir_all(root.join(".git")).unwrap();
        fs::write(root.join(".git"), "gitdir: /elsewhere\n").unwrap();
        assert_eq!(guard(&root.join("tasks/out.dat")).unwrap_err().code, Code::E_OUTPUT_PATH);
        assert!(guard(&root.join("private/out.dat")).is_ok());
        fs::remove_dir_all(&root).unwrap();
    }
}
