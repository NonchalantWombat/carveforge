//! Desktop shortcut installer for Windows (.bat) and Linux (.desktop).

use std::env;
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

pub const APP_ID: &str = "org.carveforge.Studio";

pub fn build_desktop_entry(exe_path: &Path) -> String {
    let exe_str = exe_path.to_string_lossy().replace('"', "\\\"");
    let dir_str = exe_path
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .to_string_lossy();
    format!(
        "[Desktop Entry]\n\
         Version=1.0\n\
         Type=Application\n\
         Name=CarveForge\n\
         GenericName=CNC CAD/CAM Studio\n\
         Comment=Offline CNC CAD/CAM & G-Code Studio\n\
         Exec=\"{exe_str}\"\n\
         Path={dir_str}\n\
         Icon={APP_ID}\n\
         Terminal=false\n\
         Categories=Graphics;Engineering;3DGraphics;\n\
         Keywords=CNC;CAM;CAD;G-Code;STL;SVG;DXF;Carve;\n\
         StartupNotify=true\n\
         StartupWMClass={APP_ID}\n"
    )
}

pub fn install_desktop_shortcut() -> io::Result<PathBuf> {
    let exe = env::current_exe()?;
    if cfg!(target_os = "windows") {
        let userprofile = env::var("USERPROFILE").unwrap_or_else(|_| ".".into());
        let desktop = PathBuf::from(userprofile).join("Desktop");
        fs::create_dir_all(&desktop)?;
        let bat_path = desktop.join("CarveForge.bat");
        let dir = exe.parent().unwrap_or_else(|| Path::new("."));
        let content = format!(
            "@echo off\r\ncd /d \"{}\"\r\nstart \"\" \"{}\" %*\r\n",
            dir.display(),
            exe.display()
        );
        fs::write(&bat_path, content)?;
        Ok(bat_path)
    } else {
        let data_home = env::var("XDG_DATA_HOME").unwrap_or_else(|_| {
            let home = env::var("HOME").unwrap_or_else(|_| ".".into());
            format!("{}/.local/share", home)
        });
        let apps_dir = PathBuf::from(data_home).join("applications");
        fs::create_dir_all(&apps_dir)?;
        let desktop_dst = apps_dir.join(format!("{APP_ID}.desktop"));
        fs::write(&desktop_dst, build_desktop_entry(&exe))?;
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mut perms = fs::metadata(&desktop_dst)?.permissions();
            perms.set_mode(0o755);
            fs::set_permissions(&desktop_dst, perms)?;
        }
        Ok(desktop_dst)
    }
}
