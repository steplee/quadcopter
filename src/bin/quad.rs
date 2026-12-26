use quadcopter::{
    Result,
    airframe::Project,
    flight::{Flight, FlightSettings, Scenario},
    mission_file,
    pipeline::Pipeline,
    recording::{Reader, ReplaySettings, Writer},
};
use std::{
    fs::File,
    io::{BufReader, BufWriter},
    path::Path,
};

fn simulate(
    scenario: Scenario,
    output: &Path,
    project: Project,
    settings: FlightSettings,
) -> Result<()> {
    let flight = Flight::new(scenario, project, settings)?;
    let mut writer = Writer::new(BufWriter::new(File::create_new(output)?), flight.header())?;
    let summary = flight.run(|frame| writer.write_frame(&frame))?;
    writer.finish()?;
    if !summary.completed {
        let phase = summary
            .landing_reason
            .map_or("Mission", |reason| reason.label());
        return Err(format!(
            "{phase} did not complete within the allotted time; partial recording saved"
        )
        .into());
    }
    if let Some(reason) = summary.landing_reason {
        eprintln!(
            "{} landing completed in {:.2} s",
            reason.label(),
            summary.elapsed_s
        );
    }
    Ok(())
}

fn replay(input: &Path, output: &Path, initial_yaw: Option<f32>, control: bool) -> Result<()> {
    let mut reader = Reader::new(BufReader::new(File::open(input)?))?;
    let heading = initial_yaw
        .or(reader.header.initial_yaw_rad)
        .ok_or("supply --yaw-deg for a recording without an initial heading")?;
    let mut config = reader.header.clone();
    config.initial_yaw_rad = Some(heading);
    let mut pipeline = Pipeline::new(&config, control)?;
    reader.header.replay = Some(ReplaySettings {
        initial_yaw_rad: heading,
        enable_control: control,
    });
    resolve_model_path(reader.header.project.as_mut(), input)?;
    let mut writer = Writer::new(BufWriter::new(File::create_new(output)?), &reader.header)?;
    while let Some(mut frame) = reader.next_frame()? {
        let result = pipeline.step(&frame)?;
        frame.replay_estimate = result.estimate;
        frame.replay_control = result.control;
        writer.write_frame(&frame)?;
    }
    writer.finish()
}

fn resolve_model_path(project: Option<&mut Project>, path: &Path) -> Result<()> {
    if let Some(model) = project.and_then(|project| project.model.as_mut())
        && Path::new(&model.path).is_relative()
    {
        let base = path.canonicalize()?;
        let absolute = base
            .parent()
            .ok_or("project or recording has no parent directory")?
            .join(&model.path);
        model.path = absolute.to_str().ok_or("model path is not UTF-8")?.into();
    }
    Ok(())
}

const USAGE: &str = "Usage:
  quad simulate <output.qlog>
  quad simulate mission <output.qlog> [seconds] [project.json|-] [seed] [--config <sensors.json>] [--plan <mission.json>]
  quad simulate <hover|free-fall|roll|closed-hover|waypoint> <output.qlog> <seconds> [project.json|-] [seed] [--config <sensors.json>]
  quad replay <input.qlog> <output.qlog> [--yaw-deg <degrees>] [--estimate-only]
  quad airframe <project.json>";

fn run() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("simulate") if args.len() == 2 => simulate(
            Scenario::Mission,
            Path::new(&args[1]),
            Project::default(),
            FlightSettings::default(),
        ),
        Some("simulate") if args.len() >= 3 => {
            let scenario = Scenario::parse(&args[1])?;
            let mut settings = FlightSettings::default();
            let mut arguments = args[3..].iter().map(String::as_str).peekable();
            if let Some(seconds) = arguments.next_if(|text| !text.starts_with("--")) {
                settings.seconds = seconds.parse()?;
            } else if scenario != Scenario::Mission {
                return Err("supply a duration for this scenario".into());
            }
            let project_path = arguments.next_if(|text| !text.starts_with("--"));
            let seed = arguments
                .next_if(|text| !text.starts_with("--"))
                .map(str::parse)
                .transpose()?;
            while let Some(option) = arguments.next() {
                match option {
                    "--config" => {
                        let path = arguments
                            .next()
                            .ok_or("missing sensor configuration path")?;
                        settings.simulation =
                            serde_json::from_reader(BufReader::new(File::open(path)?))?;
                    }
                    "--plan" if scenario == Scenario::Mission => {
                        let path = arguments.next().ok_or("missing mission plan path")?;
                        settings.mission = mission_file::load(path)?;
                    }
                    _ => return Err(USAGE.into()),
                }
            }
            if let Some(seed) = seed {
                settings.simulation.seed = seed;
            }
            let project = match project_path {
                None | Some("-") => Project::default(),
                Some(path) => {
                    let mut project = Project::load(path)?;
                    resolve_model_path(Some(&mut project), Path::new(path))?;
                    project
                }
            };
            simulate(scenario, Path::new(&args[2]), project, settings)
        }
        Some("replay") if args.len() >= 3 => {
            let mut yaw = None;
            let mut control = true;
            let mut options = args[3..].iter();
            while let Some(option) = options.next() {
                match option.as_str() {
                    "--yaw-deg" => {
                        yaw = Some(
                            options
                                .next()
                                .ok_or("missing yaw in degrees")?
                                .parse::<f32>()?
                                .to_radians(),
                        )
                    }
                    "--estimate-only" => control = false,
                    _ => return Err(USAGE.into()),
                }
            }
            replay(Path::new(&args[1]), Path::new(&args[2]), yaw, control)
        }
        Some("airframe") if args.len() == 2 => {
            let project = Project::default();
            let mut writer = BufWriter::new(File::create_new(&args[1])?);
            serde_json::to_writer_pretty(&mut writer, &project)?;
            use std::io::Write;
            writer.flush()?;
            Ok(())
        }
        Some("--help" | "-h") => {
            println!("{USAGE}");
            Ok(())
        }
        _ => Err(USAGE.into()),
    }
}

fn main() {
    if let Err(error) = run() {
        eprintln!("{error}");
        std::process::exit(1);
    }
}
