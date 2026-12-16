# IonoRes-Spp Toolbox user guide

IonoRes-Spp compares ionospheric processing strategies in multi-GNSS single-point positioning. The Toolbox executable supports RINEX post-processing, phone log conversion to RINEX, and replay of recorded sessions. Both post-processing and RINEX replay can write accuracy statistics and plots against reference coordinates.

Extract the source archive or clone the repository before building. The manuscript examples are included under `Sample_data/`; see [paper cases](../Sample_data/README.md).

## Build on Linux or WSL

Install GNU g++ with C++17 support, GNU Make and the zlib development headers. From the root of the source archive or repository:

```sh
make -C toolbox -j4
build/ionores-spp-toolbox/ionores-spp --help
build/ionores-spp-toolbox/ionores-spp --version
```

CMake 3.22 or newer is an alternative:

```sh
cmake -S toolbox -B build/toolbox-cmake -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build build/toolbox-cmake --parallel 4
ctest --test-dir build/toolbox-cmake --output-on-failure
```

The standalone target uses C++ compilation for the complete numerical code and has no Android SDK, Java, JNI or APK dependency.

## Optional desktop interface

The desktop launcher uses Python 3.9 or later with Tkinter. It calls the compiled C++ executable and uses the same option and output formats as the command line. On Linux or WSL with graphical support, launch it from the extracted project:

```sh
python3 toolbox/gui.py --cli build/ionores-spp-toolbox/ionores-spp
```

If the system Python lacks Tkinter, install its Tk package, for example `python3-tk` on Ubuntu. On Windows, build the executable in WSL in a Windows-accessible location, such as a project under `/mnt/d`. Open PowerShell from the same project folder to run the Windows interface with that WSL executable:

```powershell
python toolbox/gui.py --wsl Ubuntu --cli build/ionores-spp-toolbox/ionores-spp
```

For an initial run, select **Process RINEX**, choose your OBS and NAV files and a new output folder, then select **Run**. The interface also supports **Convert phone log**, **Replay OBS / NAV**, and **Replay timed ingress**. The **Products**, **Strategies**, and **Reference / ROTI** tabs control the corresponding CLI options. For timed replay with relative product paths, set **Product path base** to the directory from which those paths resolve. By default this is the ingress file's directory. Double-click an item under **Output files** to open it. **Copy CLI command** copies the command and its working directory to the clipboard. Select a new output folder when repeating a completed run from the command line.

## Process your own RINEX data

Use a RINEX observation file and navigation data that cover the same interval. The following command runs OFF and IF12 and writes position, common-epoch and summary CSVs. Replace the two input filenames with your own paths.

```sh
build/ionores-spp-toolbox/ionores-spp post \
  --obs input.obs.rnx --nav input.nav.rnx --model-mask 0x5 \
  --output position.csv --common-epochs common.csv --summary summary.csv
```

### TOW2 manuscript workflow

The released examples are the three manuscript cases: Redmi K60 Ultra, TOW2 and HKKT. BJFS is not a release example. Run the following commands from this project root:

```sh
python3 Sample_data/run_paper_cases.py --case all --check-only
python3 Sample_data/run_paper_cases.py --case all --verify-v9
python3 Sample_data/run_paper_cases.py --case tow2 --cli build/ionores-spp-toolbox/ionores-spp
```

The input check validates the distributed sample files, products and exact V9 graphics. `--verify-v9` recalculates the three V9 references; `--verify-archived` is retained as an alias. The final command runs IGSG, IRTG and UADG and writes new combined statistics and epoch masks in `build/paper-reproduction/`. See [the V9 sample guide](../Sample_data/README.md).

The release omits the extra 10,000 m² variance for missing civil-code DCB in ordinary post-processing and retains the 0.09 m² base term and other errors. V9 GPSK / IRTG / IF12 TOW2 P95 are 10.832286763 / 2.375993611 / 2.646975384 m on 2,832 common epochs. The packaged epoch-error file covers all nine daily time series. [Release notes](../docs/RELEASE_NOTES.md) describe the policy, smartphone 1.08 m reduction and native/display ROTI units.

Use **Load TOW2 paper sample** in the GUI for the bundled observations and products. That button loads the IGSG all-model batch; the case runner additionally processes IRTG and UADG and computes the nine-method intersection. The GUI's all-selected-model summary is a different sample intersection from the paper's nine-method table.

| Output | Content |
| --- | --- |
| `positions.csv` | Coordinates, solution status, failures, used satellites and input traces. |
| `common.csv` | Success intersection over the models selected for that CLI run. |
| `summary.csv` | Each model's own successful epochs and the selected-model common epochs. STD uses n−1. P68 retains nearest rank; P95 uses linear interpolation on sorted absolute errors at rank `(n−1)*0.95`, matching the manuscript. |
| `errors.csv` | Per-epoch ENU, horizontal and 3D errors against the reference. |
| `paper_common_statistics.csv` | TOW2 nine-method statistics combined across IGSG, IRTG and UADG runs. |

The input `--obs` accepts RINEX observations, including supported gzip and Compact RINEX combinations. The RINEX reader also supports compressed navigation files. `--ionex` accepts plain IONEX, gzip and Unix compress. `--sbas` accepts supported plain or compressed SBAS message files. All output paths must be new. Set `--elevation DEG` to change the default 15° cutoff. Set `--navsys MASK` to change the default system mask `0x7d`. GPS, GLONASS, Galileo, QZSS and BeiDou can contribute to SPP. NavIC retains its historical exclusion from SPP. The optional external DCB path enables selected-file mode. With no path, external legacy DCB is disabled. IONEX-header DCB entries apply to the corresponding GIM strategy. Other strategies use the external DCB state and the existing constellation- and signal-specific broadcast fallbacks. Postprocessed IF12 and IFLC-Auto prioritize applicable external code-to-reference DCB, including valid zero values, while retaining the broadcast clock-reference transfers needed by the chosen frequencies.

Supply `--metadata FILE.if12meta` to use an Android-exported observation companion. Use its original `--obs` file, including the original compressed bytes if applicable. The CLI checks both SHA-256 digests in the companion footer before starting the solver and rejects a mismatch before creating the result CSV.

To use multiple selected DCB files, supply one quoted argument such as `--dcb 'first.DCB|second.DCB'`. `--dcb-mode auto` searches the observation and navigation directories before applying any explicitly selected members. `--dcb-mode disabled` ignores external bias files.

| Bit in `--model-mask` | Processing strategy |
| --- | --- |
| 0 | OFF |
| 1 | GPS Klobuchar |
| 2 | Fixed dual-frequency IF12 |
| 3 | Automatic dual-frequency IF |
| 4 | IONEX GIM |
| 5 | BDS Klobuchar |
| 6 | BDGIM |
| 7 | NeQuick-G |
| 8 | NTCM-G |
| 9 | SBAS, with an applicable `--sbas` message file |

The default mask `0x1ff` runs bits 0–8. For OFF and IF12 only, use `--model-mask 0x5`. A missing product can yield a failure row for its strategy while other strategies continue. Use `status`, `failure_stage`, `failure_code`, `integrity_status` and `error_message` to interpret individual epochs. Position columns are in ECEF metres or degrees and ellipsoidal metres. Receiver clock bias is in seconds.

### Dual-frequency options

`--if12-pairs` takes five IDs in GPS, GLONASS, Galileo, BeiDou, QZSS order. The default is `1,3,4,7,9`. For instance, `--if12-pairs 2,3,5,8,10` sets GPS L1/L5, GLONASS G1/G2, Galileo E1/E5b, BeiDou B1C/B2a and QZSS L1/L5. Missing or inadmissible signals at an epoch can make the fixed pair unavailable.

| System | Supported pair IDs |
| --- | --- |
| GPS | 1 L1/L2, 2 L1/L5 |
| GLONASS | 3 G1/G2 |
| Galileo | 4 E1/E5a, 5 E1/E5b |
| BeiDou | 6 B1I/B3I, 7 B1I/B2I, 8 B1C/B2a, 11 B1I/B2a |
| QZSS | 9 L1/L2, 10 L1/L5 |

`--if12-policy unified` uses the default pseudorange uncertainty policy. `--if12-policy legacy` enables the historical IF12 policy for comparisons. The default `--if-covariance diagonal` uses the diagonal assumption for unknown cross-frequency covariance. `upper-bound` applies the conservative bound where the selected solver policy supports it.

### Precise ROTI batch

Use `--roti-mode monitor` to monitor 5 s ΔTEC over a 300 s window. Use `--roti-mode augment --roti-weight 4` for disturbance-dependent code weighting, `5` for quiet-reference code weighting or `6` for the equal-weight control. Both modes require GPS-only IF12 (`--navsys 0x1 --model-mask 0x4`), a 15° mask and a new `--roti-directory`. Use `--roti-qc 2` through `5` for `ORI_MW_GF`, `MW_GF`, `ADAPTIVE_GF_DI`, and `ADAPTIVE_GF_ROTI`, respectively. The augmentation path requires `--roti-config`. To use a specific legacy code-bias product, pass `--dcb-mode selected --dcb FILE`; automatic DCB search is unavailable with `--roti-config`. The output directory contains ROTI and solver diagnostics and the prepared OBS SHA-256. A precise run also writes IF code-noise records in `roti_noise_records.csv`.

`--roti-config` reads the UTF-8 native configuration exported as `roti_precise_configuration.native` by a precise ROTI run. Retain its frozen SP3, CLK and ANTEX files. The bundled HKKT configuration uses paths relative to the project root; the loader resolves product paths against the process working directory. The case runner sets that directory explicitly. V1 uses separate lines for the schema (`IONOSPP_ROTI_PRECISE_V1`), station ECEF XYZ, antenna ENU, start and end as `week tow week tow`, pressure (hPa), temperature (K) and fractional humidity on one line, fitted flag (0 or 1), and four coefficient triples. These are followed by SP3 count and paths, CLK count and paths, and the ANTEX path. Each product path occupies one line. A broadcast-correction comparison exported with the V2 header (`IONOSPP_ROTI_PRECISE_V2`) can be used in monitor mode with `--roti-weight 0`. Supply a validated configuration and local precise products covering the interval being solved.

With `--roti-config`, `--roti-meteorology CSV` supplies measured station meteorology for Hopfield. Use the header `tow,pressure_hpa,temperature_k,humidity` and increasing GPS seconds of week on the configuration's starting week. The program interpolates between records and holds endpoint values for up to 60 seconds. Without the option, it uses the constant values in the native configuration.

### Convert one raw phone log to RINEX

```sh
build/ionores-spp-toolbox/ionores-spp log-to-rinex gnss_log.txt reconstructed
```

The input is the text log with the `# Raw,` column header and `Raw,` records. The converter accepts IonoRes-Spp's `RawIngress` and `NavMeta` timing records when present. It passes measurements and navigation frames through the shared C++ decoders and creates `capture.obs.rnx` (RINEX 3.05), `capture.nav.rnx` (RINEX 4.02), and the sealed `capture.obs.rnx.if12meta`. A log can contain enough observations and too few complete navigation pages. In that case the command reports the missing NAV and external navigation is needed for positioning. NTRIP bytes and downloaded IONEX products are separate inputs in the Android session archive.

### Replay the recorded OBS/NAV and assess its accuracy

```sh
build/ionores-spp-toolbox/ionores-spp replay-rinex \
  --obs reconstructed/capture.obs.rnx \
  --nav reconstructed/capture.nav.rnx \
  --model-mask 0x1 --output replay.csv \
  --reference-file rtk_reference.csv \
  --summary replay.summary.csv --errors replay.errors.csv --plot replay.svg
```

The same command accepts the OBS and NAV exported directly by the APK. Keep the OBS companion under its original name for automatic detection. `--metadata FILE` selects an explicit companion. Use `--ionex`, `--sbas`, `--cnav` and `--dcb` for products needed by the selected models. RINEX replay uses the available files as a post-processed run. The timed `replay` command described below applies recorded arrivals.

For a static survey point, use `--reference-xyz X,Y,Z` or an RTK CSV with one row and `ECEF_X_m,ECEF_Y_m,ECEF_Z_m` columns. For SINEX add `--reference-station CODE`. For a moving survey, provide a CSV with `gps_week,gps_tow_s,x_m,y_m,z_m` columns, or a space-delimited `.pos` file with a GPST header and ECEF or latitude/longitude/ellipsoidal height. A quality column (`quality` or `Q`) selects fixed solutions (`1`). Timed reference matches use the nearest epoch within `--reference-tolerance` seconds (default 0.25 s). Unmatched epochs have blank errors and do not enter error statistics. `--reference-up` adds a measured offset in local Up from the supplied point to the phone reference point. Compare like physical reference points when reporting vertical and 3D accuracy.

`--errors` writes per-epoch ENU, horizontal and 3D errors. Open the `--plot` SVG in a browser. With a reference it shows five error series per selected model. Without a reference it shows displacement relative to the first successful solution. The same evaluation options are available for `post`.

## Replay an archived smartphone session

Use a recorded ingress file containing normalized observations, ordered broadcast navigation events, optional RTCM byte offsets and explicit GIM product selections. Preserve the referenced product and RTCM paths relative to the working directory or update them to their local paths before replay.

```sh
build/ionores-spp-toolbox/ionores-spp replay SESSION.txt replay.csv 50
```

Use limit `0` to read the entire file. The optional final argument is a bit mask indexed by realtime strategy ID, as defined by the Android API. It differs from the `post` bit order. The CSV includes solution state, satellite and IF-pair signatures, and navigation traces. CPU time and the wall-clock time at which the replay loaded a GIM file depend on the run.

### Raw observations and timed replay

`raw-epochs` takes one little-endian version 1 clock header followed by its measurement records for each callback. It writes a result header followed by the normalized signals for that callback, including zero-count headers for callbacks with no usable measurements. The record definitions and units are in `ionospp_raw_epoch.h`. A new output path is required. The optional final argument applies the controlled-comparison C/N₀ mask, identical-signal selection and solver ordering.

```sh
build/ionores-spp-toolbox/ionores-spp raw-epochs callback-input.bin callback-output.bin
build/ionores-spp-toolbox/ionores-spp raw-epochs callback-input.bin solver-input.bin 25
build/ionores-spp-toolbox/ionores-spp gps-lnav timed-ingress.txt gps-products.txt
build/ionores-spp-toolbox/ionores-spp replay timed-ingress.txt replay.csv 0
```

The `INGRESS 2` stream uses the elapsed monotonic timestamp embedded in each `C` or `N` record. Each RTCM byte-prefix update and GIM product selection follows an `AT` timestamp. Each solve follows its `T` cutoff. The reader rejects out-of-order timestamps and checks the ordered signal-identity hash before solving. Clock records supply the reference time for navigation decoding when their week is within one week of the session week in `CONFIG` and their time of week is valid. The v2 stream carries the uncertainty states, time-alignment metadata and selected Android ISB values alongside each signal. GPS and QZSS L1 C/A, GPS CNAV/CNAV2 and Android SBAS messages are dispatched from their `N` payloads. NavIC L5 subframes 1 and 2 use the same decoder as the Android app. A valid pair is counted in the replay log and stored in a diagnostic ephemeris cache. NavIC L5 decoding is diagnostic, consistent with the positioning coverage before migration. `gps-lnav` exports decoded GPS ephemeris and Klobuchar records for inspection.

For structured capture archives, `util/verify_toolbox_raw_epochs.py` prepares callbacks from the Android Raw and RawIngress records and checks the result against the archived normalized epoch. For timed replay preparation, produce a `capture-N.solver.bin` file with the C/N₀ mask from the corresponding session manifest. `util/prepare_toolbox_recorded_replay.py` checks those C++ solver inputs against the archived signal identities and builds the timed stream. Use Python 3.11 or later for both helper scripts. Both accept `--help`. RTCM availability uses the first recorded snapshot reporting each cumulative prefix. IONEX availability uses the recorded first solve that selected the archived product. Those timestamps define conservative playback of the recorded inputs. Live downloads, socket state, and navigation cache carried over from earlier sessions are outside this replay.

## Android companion

The optional [Android companion](../docs/Android.md) uses the C++17 native library for observation processing, SPP, and result analysis. It supplies system callbacks, clock fields and platform I/O, and displays the returned results.
