//! Wizard transitions are independent of egui and testable with a fake backend.
use crate::firmware_files as files;
use fwmod::codec::BuildMode;
use fwmod::{Artifact, Build, Catalogue, Code, Recipe, Result, err, json::Value, obj};
use std::{
    io::Cursor,
    path::{Path, PathBuf},
};
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Phase {
    Open,
    Choices,
    Review,
    Complete,
}
#[derive(Clone, Default)]
pub struct Choices {
    pub stock_repack: bool,
    pub region: Option<String>,
    pub gc_tx: bool,
    pub labels: Vec<(String, String)>,
    pub logo: Option<PathBuf>,
    pub invert: bool,
    pub keep_ring: bool,
    pub loader: Option<String>,
    pub allow_tx_labels: bool,
    pub custom_recipes: Vec<PathBuf>,
}
impl Choices {
    pub fn coverage(&self) -> bool {
        self.gc_tx || self.region.is_some()
    }
}
#[derive(Clone)]
pub struct OptionInfo {
    pub id: String,
    pub key: String,
    pub title: String,
    pub summary: String,
    pub group: String,
    pub warnings: Vec<String>,
    pub available: bool,
    pub reason: String,
}
#[derive(Clone)]
pub struct Summary {
    pub model: String,
    pub version: String,
    pub options: Vec<OptionInfo>,
    pub logo: std::result::Result<(), String>,
    pub labels: std::result::Result<(), String>,
    pub capabilities: Value,
    pub build_mode: BuildMode,
    pub media_available: bool,
}
pub trait Backend: Send {
    fn inspect(&mut self, path: &Path) -> Result<Summary>;
    fn review(&mut self, choices: &Choices, confirmed: bool) -> Result<Artifact>;
    fn save_stock(&mut self, path: &Path) -> Result<()>;
    fn sd_folder(&self) -> Result<String>;
    fn pi_name(&self) -> Result<String>;
    fn pi_image(&self, template: &Path, a: &Artifact) -> Result<Vec<u8>>;
}
pub struct Engine {
    catalogue: Catalogue,
    build: Option<Build>,
}
impl Engine {
    pub fn bundled() -> Result<Self> {
        Ok(Self {
            catalogue: Catalogue::bundled()?,
            build: None,
        })
    }
    pub fn new(catalogue: Catalogue) -> Self {
        Self {
            catalogue,
            build: None,
        }
    }
    /// The wizard ships with only the synthetic demo, so it works out of the box
    /// with no firmware or Icom tables present. Real radios are added by pointing
    /// [`Engine::load_tables`] at a bring-your-own table directory.
    pub fn starter() -> Self {
        Self::new(fwmod::radios::demo::examples())
    }
    /// Merge a user-supplied directory of tables and recipes (the layout
    /// `Catalogue::load` expects: `<dir>/radios/*.json`, `<dir>/recipes/**/*.json`)
    /// into the catalogue, keeping the demo available alongside them.
    pub fn load_tables(&mut self, dir: &Path) -> Result<()> {
        let extra = Catalogue::load(dir)?;
        self.catalogue.profiles.extend(extra.profiles);
        self.catalogue.recipes.extend(extra.recipes);
        Ok(())
    }
    /// The synthetic demo stock bytes, for the "Try the demo" action.
    pub fn demo_stock() -> Vec<u8> {
        fwmod::radios::demo::stock()
    }
    /// The worked demo recipe as canonical JSON, for the "Try the demo" action.
    pub fn demo_recipe() -> String {
        Recipe::generated(fwmod::radios::demo::recipe_value())
            .expect("the demo recipe is valid")
            .canonical()
    }
    fn build(&self) -> Result<&Build> {
        self.build
            .as_ref()
            .ok_or_else(|| err(Code::E_PARAMETER, "open stock first"))
    }
}
impl Backend for Engine {
    fn inspect(&mut self, path: &Path) -> Result<Summary> {
        self.build = None;
        let raw = files::read_limited(path, 32 << 20)?;
        let profile = self.catalogue.identify(&raw)?;
        let b = Build::new(&raw, profile, false)?;
        let options = b
            .profile
            .codec
            .choices(&b.profile)?
            .into_iter()
            .map(|r| {
                let capability = b.profile.table(&r.feature);
                OptionInfo {
                    id: r.id.clone(),
                    key: r.id,
                    title: r.title,
                    summary: r.summary,
                    group: r.group,
                    warnings: r.warnings,
                    available: capability.is_ok(),
                    reason: capability.err().map(|e| e.to_string()).unwrap_or_default(),
                }
            })
            .collect();
        let logo = b
            .profile
            .table("logo")
            .map(|_| ())
            .map_err(|e| e.to_string());
        let labels = b
            .profile
            .table("labels")
            .map(|_| ())
            .map_err(|e| e.to_string());
        let s = Summary {
            model: b.profile.model().into(),
            version: b.profile.version().into(),
            options,
            logo,
            labels,
            capabilities: b.profile.capabilities(),
            build_mode: b.profile.codec.build_mode(),
            media_available: b.profile.codec.media().is_ok(),
        };
        self.build = Some(b);
        Ok(s)
    }
    fn review(&mut self, c: &Choices, confirmed: bool) -> Result<Artifact> {
        let source = self.build()?;
        match source.profile.codec.build_mode() {
            BuildMode::Disabled(reason) => return Err(err(Code::E_CODEC, reason)),
            BuildMode::StockRepack => {
                if c.coverage()
                    || !c.labels.is_empty()
                    || c.logo.is_some()
                    || c.loader.is_some()
                    || !c.custom_recipes.is_empty()
                {
                    return Err(err(
                        Code::E_NO_TABLE,
                        "Only stock repack is proved for this radio; customisation is unavailable",
                    ));
                }
                if !c.stock_repack {
                    return Err(err(
                        Code::E_PARAMETER,
                        "select Stock repack to check the codec",
                    ));
                }
            }
            BuildMode::Recipes => {
                if c.stock_repack {
                    return Err(err(
                        Code::E_PARAMETER,
                        "stock repack is not offered for this radio",
                    ));
                }
            }
        }
        let mut b = source.clone();
        b.allow_restricted = confirmed;
        let mut rs: Vec<Recipe> = Vec::new();
        let options = source.profile.codec.choices(&source.profile)?;
        for id in [c.region.as_deref(), c.gc_tx.then_some("gc-tx")]
            .into_iter()
            .flatten()
        {
            let option = options.iter().find(|o| o.id == id).ok_or_else(|| {
                err(
                    Code::E_NO_TABLE,
                    format!("no {id} choice for this radio/release"),
                )
            })?;
            rs.push(source.generate(&option.feature, &option.params)?);
        }
        if !c.labels.is_empty() {
            rs.push(source.generate("labels",&obj!{"renames":c.labels.iter().map(|(a,b)|Value::Array(vec![a.clone().into(),b.clone().into()])).collect::<Vec<_>>(),"allow_tx_related":c.allow_tx_labels})?);
        }
        if let Some(path) = &c.logo {
            source.profile.table("logo")?;
            let bytes = files::read_limited(path, 64 << 20)?;
            let mut reader = ::image::ImageReader::new(Cursor::new(bytes))
                .with_guessed_format()
                .map_err(|e| err(Code::E_PARAMETER, e.to_string()))?;
            let mut limits = ::image::Limits::default();
            limits.max_image_width = Some(8192);
            limits.max_image_height = Some(8192);
            limits.max_alloc = Some(64 << 20);
            reader.limits(limits);
            let image = reader
                .decode()
                .map_err(|e| err(Code::E_PARAMETER, e.to_string()))?
                .to_rgba8();
            let name = path
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("logo")
                .to_ascii_lowercase()
                .chars()
                .filter(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || *c == '-' || *c == '.')
                .take(24)
                .collect::<String>();
            rs.push(source.generate("logo",&obj!{"width":image.width(),"height":image.height(),"rgba":fwmod::hex(&image),"invert":c.invert,"keep_ring":c.keep_ring,"name":if name.is_empty(){"logo"}else{&name}})?);
        }
        if let Some(id) = c.loader.as_deref() {
            let option = options
                .iter()
                .find(|o| o.id == id && o.feature == "loader")
                .ok_or_else(|| err(Code::E_NO_TABLE, "loader choice missing"))?;
            rs.push(source.generate(&option.feature, &option.params)?);
        }
        for p in &c.custom_recipes {
            rs.push(Recipe::load(&files::read_limited(p, 4 << 20)?)?)
        }
        if rs.is_empty() && !c.stock_repack {
            return Err(err(
                Code::E_PARAMETER,
                "choose at least one recipe, or use Save stock to revert",
            ));
        }
        if rs.iter().any(Recipe::affects_transmit) && !confirmed {
            return Err(err(
                Code::E_RESTRICTED,
                "region and general-coverage TX require explicit licence responsibility confirmation",
            ));
        }
        for r in rs {
            b.apply(&r)?
        }
        b.seal()
    }
    fn save_stock(&mut self, path: &Path) -> Result<()> {
        files::save_stock(path, &self.build()?.revert())
    }
    fn sd_folder(&self) -> Result<String> {
        Ok(self.build()?.profile.codec.media()?.sd_directory.into())
    }
    fn pi_name(&self) -> Result<String> {
        Ok(self.build()?.profile.codec.media()?.pi_name.into())
    }
    fn pi_image(&self, template: &Path, a: &Artifact) -> Result<Vec<u8>> {
        let b = self.build()?;
        let hook = b.profile.codec.media()?;
        let decoded = b.profile.codec.decode(&a.bytes)?;
        let template = files::read_limited(template, 16 << 20)?;
        files::pi_image(
            &template,
            &decoded.space(hook.flash_space)?.data,
            hook.loader_len,
            hook.flash_address,
            &format!("fwmod-{}", fwmod::md5(&a.bytes)),
        )
    }
}
pub struct Wizard {
    pub phase: Phase,
    pub summary: Option<Summary>,
    choices: Choices,
    confirmed: bool,
    pub artifact: Option<Artifact>,
    pub saved: Option<PathBuf>,
    backend: Box<dyn Backend>,
}
impl Wizard {
    pub fn new(backend: Box<dyn Backend>) -> Self {
        Self {
            phase: Phase::Open,
            summary: None,
            choices: Choices {
                keep_ring: true,
                ..Default::default()
            },
            confirmed: false,
            artifact: None,
            saved: None,
            backend,
        }
    }
    pub fn open(&mut self, path: &Path) -> Result<()> {
        self.phase = Phase::Open;
        self.summary = None;
        self.artifact = None;
        self.saved = None;
        self.confirmed = false;
        self.choices = Choices {
            keep_ring: true,
            ..Default::default()
        };
        let s = self.backend.inspect(path)?;
        self.summary = Some(s);
        self.phase = Phase::Choices;
        Ok(())
    }
    pub fn choices(&self) -> &Choices {
        &self.choices
    }
    pub fn confirmed(&self) -> bool {
        self.confirmed
    }
    pub fn edit(&mut self, choices: Choices) {
        self.choices = choices;
        self.confirmed = false;
        self.artifact = None;
        self.saved = None;
        if self.summary.is_some() {
            self.phase = Phase::Choices
        }
    }
    pub fn confirm(&mut self, yes: bool) {
        self.confirmed = yes;
        self.artifact = None;
        self.saved = None;
        if self.summary.is_some() {
            self.phase = Phase::Choices
        }
    }
    pub fn review(&mut self) -> Result<()> {
        if self.phase != Phase::Choices {
            return Err(err(Code::E_PARAMETER, "choose recipes before reviewing"));
        }
        if self.choices.coverage() && !self.confirmed {
            return Err(err(
                Code::E_RESTRICTED,
                "confirm the changes to transmit coverage and your licence responsibility",
            ));
        }
        let a = self.backend.review(&self.choices, self.confirmed)?;
        self.artifact = Some(a);
        self.phase = Phase::Review;
        Ok(())
    }
    pub fn save(&mut self, path: &Path) -> Result<()> {
        if self.phase != Phase::Review {
            return Err(err(
                Code::E_PARAMETER,
                "review the budget and manifest before saving",
            ));
        }
        files::save(path, self.artifact.as_ref().unwrap())?;
        self.saved = Some(path.into());
        self.phase = Phase::Complete;
        Ok(())
    }
    pub fn save_stock(&mut self, path: &Path) -> Result<()> {
        if self.summary.is_none() {
            return Err(err(
                Code::E_PARAMETER,
                "open verified stock before reverting",
            ));
        }
        self.backend.save_stock(path)
    }
    pub fn save_sd(&self, root: &Path) -> Result<PathBuf> {
        let a = self.completed()?;
        let name = self
            .saved
            .as_ref()
            .unwrap()
            .file_name()
            .unwrap()
            .to_str()
            .ok_or_else(|| err(Code::E_OUTPUT_PATH, "SD name must be UTF-8"))?;
        files::save_sd(root, &self.backend.sd_folder()?, name, a)
    }
    pub fn save_usb(&self, root: &Path, template: &Path) -> Result<PathBuf> {
        let a = self.completed()?;
        let image = self.backend.pi_image(template, a)?;
        files::save_usb(root, &self.backend.pi_name()?, &image, a)
    }
    fn completed(&self) -> Result<&Artifact> {
        if self.phase != Phase::Complete {
            return Err(err(Code::E_PARAMETER, "build and save first"));
        }
        Ok(self.artifact.as_ref().unwrap())
    }
    pub fn try_command(&self) -> Result<String> {
        self.completed()?;
        let path = self
            .saved
            .as_ref()
            .unwrap()
            .canonicalize()
            .map_err(|e| err(Code::E_PARAMETER, e.to_string()))?;
        Ok(format!(
            "tools/fw_try {} '{}' --keep",
            self.backend.pi_name()?,
            path.display().to_string().replace('\'', "'\\''")
        ))
    }
}
