//! JSON interchange for mission editing and command-line runs.

use crate::{Result, mission::MissionSettings};
use std::{
    fs::File,
    io::{BufReader, BufWriter, Write},
    path::Path,
};

pub fn load(path: impl AsRef<Path>) -> Result<MissionSettings> {
    let mission: MissionSettings = serde_json::from_reader(BufReader::new(File::open(path)?))?;
    mission.validate()?;
    Ok(mission)
}

pub fn save(path: impl AsRef<Path>, mission: &MissionSettings) -> Result<()> {
    mission.validate()?;
    let mut output = BufWriter::new(File::create_new(path)?);
    serde_json::to_writer_pretty(&mut output, mission)?;
    output.flush()?;
    Ok(())
}
