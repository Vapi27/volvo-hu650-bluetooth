use std::io::Write;

fn main() {
    embuild::espidf::sysenv::output();

    // The web page, gzip-compressed: about a third of the bytes to send, so less RAM
    // in flight while a phone loads it (0.3.0 fell to 9 KB free at a page load).
    // English by default; HU650_LANG=fr builds the French page.
    let page = match std::env::var("HU650_LANG").as_deref() {
        Ok("fr") => "src/web/index.fr.html",
        _ => "src/web/index.html",
    };
    let html = std::fs::read(page).expect(page);
    let mut gz = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::best());
    gz.write_all(&html).unwrap();
    let out = std::path::PathBuf::from(std::env::var("OUT_DIR").unwrap()).join("index.html.gz");
    std::fs::write(out, gz.finish().unwrap()).unwrap();
    println!("cargo:rerun-if-changed=src/web/index.html");
    println!("cargo:rerun-if-changed=src/web/index.fr.html");
    println!("cargo:rerun-if-env-changed=HU650_LANG");

    // Short git hash of the source tree, shown in the boot banner and by `status`.
    // tools/build.sh passes it in; a plain `cargo build` says "nogit".
    let git = std::env::var("HU650_GIT").unwrap_or_else(|_| "nogit".into());
    println!("cargo:rustc-env=HU650_GIT={git}");
    println!("cargo:rerun-if-env-changed=HU650_GIT");
}
