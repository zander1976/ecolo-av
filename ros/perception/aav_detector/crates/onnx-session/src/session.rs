//! One ONNX Runtime session on the provider asked for, and only that one.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};

use ort::environment::Environment;
use ort::logging::LogLevel;
use ort::session::builder::AutoDevicePolicy;
use ort::session::Session;

use crate::{first_that_opens, Coverage, Error, Provider, Refusal, Result};

/// Set (to anything) to see every line ONNX Runtime logs, and Core ML's compute plan.
pub const LOG_ENV: &str = "AAV_ONNX_LOG";

/// Linux: the path of the ONNX Runtime library to open (`libonnxruntime.so`, the Jetson
/// build with TensorRT and CUDA: the detector's launch file sets it). Unset or empty: the
/// system's `libonnxruntime.so`, wherever the loader finds it. Elsewhere it is linked in.
pub const DYLIB_ENV: &str = "ORT_DYLIB_PATH";

/// ONNX Runtime's lines while a session is built, kept for its [`Opened::notes`].
static NOTES: Mutex<Vec<String>> = Mutex::new(Vec::new());
/// One session built at a time, so each one's notes are its own.
static BUILDING: Mutex<()> = Mutex::new(());
static ENVIRONMENT: OnceLock<Environment> = OnceLock::new();
/// Held while the environment is built, so only one ever is: ONNX Runtime keeps the first
/// one's logger by its address, and a second one thrown away could free it under it.
static STARTING: Mutex<()> = Mutex::new(());

/// ONNX Runtime's one environment for this process. Its warnings go to stderr; its lines
/// on the providers' shares of the graph are kept as notes.
fn environment() -> Result<&'static Environment> {
    if let Some(env) = ENVIRONMENT.get() {
        return Ok(env);
    }
    let _only_one = STARTING.lock().unwrap_or_else(|e| e.into_inner());
    // Another thread may have built it while this one waited.
    if let Some(env) = ENVIRONMENT.get() {
        return Ok(env);
    }
    let echo = std::env::var_os(LOG_ENV).is_some();
    let env = init()?
        .with_name("aav-onnx")
        .with_telemetry(false)
        .with_logger(Arc::new(
            move |level, _category, _id, _location, message: &str| {
                if echo {
                    eprintln!("onnxruntime [{level:?}]: {message}");
                }
                let placement = message.contains("GetCapability")
                    || message.contains("Node placements")
                    || message.contains("number of nodes")
                    || message.contains("TensorRT EP");
                if placement {
                    if let Ok(mut notes) = NOTES.lock() {
                        notes.push(message.trim().to_owned());
                    }
                } else if !echo
                    && matches!(level, LogLevel::Warning | LogLevel::Error | LogLevel::Fatal)
                {
                    eprintln!("onnxruntime: {message}");
                }
            },
        ))
        .build()?;
    env.set_log_level(LogLevel::Verbose);
    Ok(ENVIRONMENT.get_or_init(|| env))
}

/// ONNX Runtime's environment builder. Linux: its library opened first, from
/// [`DYLIB_ENV`], an error (not ort's panic) if it isn't there.
#[cfg(target_os = "linux")]
fn init() -> Result<ort::environment::EnvironmentBuilder> {
    let path = std::env::var_os(DYLIB_ENV)
        .filter(|p| !p.is_empty())
        .map_or_else(|| PathBuf::from("libonnxruntime.so"), PathBuf::from);
    ort::init_from(&path).map_err(|e| {
        Error::Load(format!(
            "{e} (set {DYLIB_ENV} to the Jetson build's libonnxruntime.so: docs/onnx.md)"
        ))
    })
}

/// ONNX Runtime's environment builder: linked in here.
#[cfg(not(target_os = "linux"))]
fn init() -> Result<ort::environment::EnvironmentBuilder> {
    Ok(ort::init())
}

/// How to open a model, beyond its provider.
#[derive(Debug, Clone, Default)]
pub struct Options {
    /// Write ONNX Runtime's profile (a JSON trace: each node, its provider and time) to
    /// this prefix; `Session::end_profiling` finishes it.
    pub profile: Option<PathBuf>,
    /// Where Core ML and TensorRT keep what they compile; `None`: [`cache_dir`].
    pub cache: Option<PathBuf>,
}

/// A session, with what ONNX Runtime said about where it put the graph.
pub struct Opened {
    /// The session, ready to run.
    pub session: Session,
    /// The provider it opened on.
    pub provider: Provider,
    /// The providers tried before it ([`open_first`]), and why each didn't open.
    pub refused: Vec<Refusal>,
    /// Its share of the graph, if it logged one (Core ML does; the CPU takes all).
    pub coverage: Option<Coverage>,
    /// ONNX Runtime's lines on the split, as it logged them.
    pub notes: Vec<String>,
}

impl std::fmt::Debug for Opened {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Opened")
            .field("provider", &self.provider)
            .field("coverage", &self.coverage)
            .field("refused", &self.refused)
            .finish_non_exhaustive()
    }
}

/// Where a provider keeps what it compiled from the model, so the next start is quick:
/// beside the model, `models/rf-detr-nano.cache/` (outside git, as `models/` is), with
/// `coreml/` and `tensorrt/` in it. TensorRT's engines hold to its version and the GPU:
/// a new JetPack builds them again.
pub fn cache_dir(model: &Path) -> PathBuf {
    model.with_extension("cache")
}

/// Load the ONNX model at `path` onto `provider` (and the CPU for what it can't take).
///
/// # Errors
///
/// An error when ONNX Runtime cannot start, the provider cannot be set up, or the model cannot be
/// loaded.
pub fn open(path: impl AsRef<Path>, provider: Provider, options: &Options) -> Result<Opened> {
    let path = path.as_ref();
    let env = environment()?;
    let cache = options.cache.clone().unwrap_or_else(|| cache_dir(path));
    let mut builder = Session::builder(env)?;
    // ort's own default picks a device itself, and on macOS always adds Core ML (in its
    // older, half-precision format): the CPU would not be the CPU. Only what we ask.
    builder = builder
        .with_auto_device(AutoDevicePolicy::PreferCPU)
        .map_err(ort::Error::from)?
        .with_execution_providers([dispatch(provider, &cache)?])
        .map_err(ort::Error::from)?;
    if let Some(prefix) = &options.profile {
        builder = builder.with_profiling(prefix).map_err(ort::Error::from)?;
    }
    let _one_at_a_time = BUILDING.lock().unwrap_or_else(|e| e.into_inner());
    take_notes();
    let session = builder.commit_from_file(path)?;
    let notes = take_notes();
    Ok(Opened {
        session,
        provider,
        refused: Vec::new(),
        coverage: Coverage::from_log(&notes),
        notes,
    })
}

/// Load the ONNX model at `path` onto the first of `candidates` that opens
/// ([`Provider::candidates`]: `auto` is TensorRT, CUDA, then the CPU on the Orin); the
/// ones before it, and why, are in [`Opened::refused`].
///
/// # Errors
///
/// [`Error::Load`] when ONNX Runtime's library can't be opened (no provider can run then);
/// [`Error::NoProvider`], with each one's reason, when none opens.
pub fn open_first(
    path: impl AsRef<Path>,
    candidates: &[Provider],
    options: &Options,
) -> Result<Opened> {
    let path = path.as_ref();
    environment()?;
    let found =
        first_that_opens(candidates, |p| open(path, p, options)).map_err(Error::NoProvider)?;
    Ok(Opened {
        refused: found.refused,
        ..found.opened
    })
}

fn take_notes() -> Vec<String> {
    NOTES
        .lock()
        .map(|mut n| std::mem::take(&mut *n))
        .unwrap_or_default()
}

/// The provider's registration, its compiled model kept in `cache`; an error if this build
/// lacks it.
#[allow(unused_variables)] // `cache`: only Core ML and TensorRT keep one
fn dispatch(provider: Provider, cache: &Path) -> Result<ort::ep::ExecutionProviderDispatch> {
    match provider {
        Provider::Cpu => Ok(ort::ep::CPU::default().build()),
        #[cfg(feature = "coreml")]
        Provider::CoreMl => {
            use ort::ep::coreml::{ComputeUnits, ModelFormat};
            use ort::ep::ArbitrarilyConfigurableExecutionProvider;
            // ML Program: Core ML's newer format, full precision (the detector: 802 of
            // 808 nodes; the older NeuralNetwork: 673, in 94 pieces, half precision).
            // Static shapes: our models' are fixed, and Core ML's plan is better for it.
            Ok(ort::ep::CoreML::default()
                .with_model_format(ModelFormat::MLProgram)
                .with_compute_units(ComputeUnits::All)
                .with_static_input_shapes(true)
                .with_profile_compute_plan(std::env::var_os(LOG_ENV).is_some())
                .with_arbitrary_config("ModelCacheDirectory", cache.join("coreml").display())
                .build()
                .error_on_failure())
        }
        #[cfg(feature = "cuda")]
        Provider::Cuda => Ok(ort::ep::CUDA::default().build().error_on_failure()),
        // Half precision (as the Jetsons are usually run); the engine and the timing cache
        // kept, so only the first start builds them (minutes on the Orin). Untested.
        #[cfg(feature = "tensorrt")]
        Provider::TensorRt => {
            let dir = cache.join("tensorrt");
            Ok(ort::ep::TensorRT::default()
                .with_fp16(true)
                .with_engine_cache(true)
                .with_engine_cache_path(dir.display())
                .with_timing_cache(true)
                .with_timing_cache_path(dir.display())
                .build()
                .error_on_failure())
        }
        #[allow(unreachable_patterns)] // only with every provider built in
        other => Err(Error::Provider(format!(
            "{other}: this build lacks it (cargo feature {other})"
        ))),
    }
}
