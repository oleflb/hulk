use super::*;
use color_eyre::eyre::eyre;
use web_sys::Storage;

fn storage() -> Result<Storage> {
    web_sys::window()
        .and_then(|window| window.local_storage().ok().flatten())
        .wrap_err("Browser storage unavailable")
}

pub fn directory() -> Result<PathBuf> {
    Ok("twix/presets".into())
}

pub fn list(directory: &Path) -> Result<Vec<PathBuf>> {
    let store = storage()?;
    let mut paths = Vec::new();
    for index in 0..store.length().map_err(|e| eyre!("{e:?}"))? {
        if let Some(key) = store.key(index).map_err(|e| eyre!("{e:?}"))? {
            let path = PathBuf::from(key);
            if path.parent() == Some(directory) && path.extension().is_some_and(|ext| ext == "json")
            {
                paths.push(path);
            }
        }
    }
    paths.sort();
    Ok(paths)
}

pub fn load(path: &Path) -> Result<String> {
    storage()?
        .get_item(&path.to_string_lossy())
        .map_err(|e| eyre!("{e:?}"))?
        .wrap_err("Preset not found")
}

pub fn exists(path: &Path) -> bool {
    load(path).is_ok()
}

pub fn save(path: &Path, serialized: &str) -> Result<()> {
    TwixLayout::validate(serialized)?;
    storage()?
        .set_item(&path.to_string_lossy(), serialized)
        .map_err(|e| eyre!("{e:?}"))
}

pub fn remove(path: &Path) -> Result<()> {
    storage()?
        .remove_item(&path.to_string_lossy())
        .map_err(|e| eyre!("{e:?}"))
}
