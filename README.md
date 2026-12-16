# RADIX-IonoRes-Spp

**Modern ionospheric information for real-time, multi-GNSS single point positioning on Android.**

RADIX-IonoRes-Spp (IonoRes-Spp) is a research toolbox that applies modern broadcast ionospheric models and real-time global ionospheric maps directly to raw smartphone GNSS measurements. It runs correction strategies in parallel on the same incoming observations, helping researchers measure how ionospheric information changes positioning accuracy. An Android application and a standalone C++ Toolbox share the pseudorange positioning engine.

The distribution includes source code, a publisher-signed Android APK, an English user manual, and the inputs, per-epoch results and figures for the three experiments in **IonoRes-Spp_V9(1)_(1)**. Software version: **1.0**. English manual: **release-aligned supplied edition**.

## What the toolbox provides

| Capability | Implementation and purpose |
| --- | --- |
| Raw Android GNSS processing | Derives pseudoranges and decodes broadcast navigation messages on the device; estimates position with weighted least squares. |
| Modern ionospheric corrections | GPS Klobuchar (GPSK), BeiDou Klobuchar (BDSK), BDGIM, NeQuick-G and NTCM-G; IRTG/UADG real-time GIM products; applicable SBAS ionospheric grids. |
| Controlled strategy comparison | Runs multiple strategies on shared observations and records solutions, satellite sets, failures and input traces. |
| Multi-GNSS and dual-frequency processing | Supports GPS, GLONASS, Galileo, BeiDou and QZSS positioning, fixed IF12 pairs and adaptive IFLC-Auto selection. NavIC navigation decoding is diagnostic; it does not add NavIC positioning. |
| GPS elevation- and ROTI-dependent weighting | Optional GPS L1/L2 ionosphere-free post-processing using carrier-phase disturbance information and frozen precise products. |
| Interchange and reproduction | RINEX OBS/NAV export, RINEX post-processing, phone-log conversion, recorded-session replay, accuracy statistics and CSV/SVG outputs. |
| Desktop access | GNU Make or CMake build, command-line processing and an optional Python/Tk interface. |

Correction-model names do not select constellations. A strategy is usable only when the required signals, decoded parameters and products are available. Device and firmware support therefore affects the real-time comparison. The positioning engine performs pseudorange SPP; the RTK measurements in the smartphone experiment supply the reference coordinates.

## Results reported in V9

The following are results for the supplied experiments, with the manuscript's fixed reference points and sample selections.

| Experiment | Comparison domain | Main result |
| --- | --- | --- |
| **Redmi K60 Ultra, 6 November 2026** | Six real-time strategies; 4,153 common epochs with identical final satellite sets | RT-GIM reduced 3D-error P95 from **10.04 m to 5.24 m**, a **47.8%** reduction relative to GPSK. NeQuick-G and RT-GIM reduced 3D RMSE by **49.8%** and **53.1%**. |
| **TOW2, 16 September 2024** | Nine strategies; 2,832 common valid epochs from 2,880 input epochs | GPSK P95 was **10.83 m**. The seven alternatives achieved **2.38–5.26 m**; archived IRTG gave **2.38 m**, IF12 **2.65 m**, and NeQuick-G **3.45 m**. |
| **HKKT disturbance, 15–16 March 2001** | Two weighting schemes; 720 same-satellite paired epochs, with 180 epochs in the disturbance interval | Adding ROTI to elevation-dependent weighting reduced disturbance vertical RMSE from **0.778 m to 0.697 m** (**10.46%**); horizontal RMSE improved by **6.39%**. |

![V9 smartphone positioning results: 3D-error ECDF and component RMSE reductions](Sample_data/figure/Fig3.png)

The results illustrate two complementary routes: improving the ionospheric delay correction and using satellite-specific disturbance information in the observation weights. NeQuick-G demonstrates the value of broadcast ionospheric parameters without an external GIM feed. The HKKT weighting result comes from geodetic GPS post-processing and is evaluated separately from the real-time smartphone experiment.

The phone results use the original recorded real-time coordinates with a common **1.08 m installation-height reduction**. TOW2 uses the current ordinary post-processing policy without the extra 10,000 m² missing-civil-DCB variance. HKKT plots rate-based ROTI in TECU/min; the manual explains the factor of 12 relating it to the unchanged native 5 s delta-TEC window metric. See the [sample guide](Sample_data/README.md) for the full data definitions and [release notes](docs/RELEASE_NOTES.md) for provenance and validation.

## Get started

Run all commands from the extracted `RADIX-IonoRes-Spp-main` directory. Paths may be changed to suit the extraction location.

### 1. Verify the distribution and manuscript data

Python 3.9 or newer is sufficient; these checks do not require a solver or network connection.

```sh
python3 util/verify_release.py --strict
python3 Sample_data/run_paper_cases.py --case all --check-only
python3 Sample_data/run_paper_cases.py --case all --verify-v9
```

These commands verify the distributed files, all **47 sample inputs**, the reference files and five original V9 figures, then independently recalculate the three cases' statistics. `--verify-archived` remains an alias for `--verify-v9`. On Windows, use `python` if that is your Python command. After creating local build or result files, omit `--strict` to allow additional files.

### 2. Install the signed Android application

Use [the signed APK](apk/IonoRes-Spp-1.0-release-signed.apk) on Android 7.0/API 24 or newer with raw GNSS measurement support. With Android Platform-Tools and an authorized device:

```sh
adb install -r apk/IonoRes-Spp-1.0-release-signed.apk
```

The application ID is `com.ionores.spp`, versionName `1.0`, versionCode `1`. The English APK uses the original publisher's signing certificate. APK hashes and certificate details are recorded in [SIGNING_INFO.json](apk/SIGNING_INFO.json). The source archive contains no private key or password. Follow [the Android guide](docs/Android.md) for source builds, permissions, recording and post-processing.

### 3. Build the standalone Toolbox

On Linux or WSL, install GNU g++ with C++17 support, GNU Make and zlib development headers:

```sh
make -C toolbox -j4
build/ionores-spp-toolbox/ionores-spp --version
build/ionores-spp-toolbox/ionores-spp --help
```

The standalone executable does not require the Android SDK or JNI. Alternatively, use CMake 3.22 or newer:

```sh
cmake -S toolbox -B build/toolbox-cmake \
  -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build build/toolbox-cmake --parallel 4
ctest --test-dir build/toolbox-cmake --output-on-failure
```

### 4. Run a new TOW2 calculation

```sh
python3 Sample_data/run_paper_cases.py --case tow2 \
  --cli build/ionores-spp-toolbox/ionores-spp
```

This runs the IGSG, IRTG and UADG product batches and combines the nine-method success intersection. New positions, errors, logs and statistics are written to a new `build/paper-reproduction/tow2-TIMESTAMP/` directory. Use `--output NEW_DIRECTORY` to choose another unused directory. The packaged reference outputs remain separate. For a CMake build, substitute `build/toolbox-cmake/ionores-spp` after `--cli`.

For the optional graphical launcher, install Python 3.9+ with Tkinter:

```sh
python3 toolbox/gui.py --cli build/ionores-spp-toolbox/ionores-spp
```

On Windows, the Tk interface can call a WSL-built executable:

```powershell
python toolbox/gui.py --wsl Ubuntu --cli build/ionores-spp-toolbox/ionores-spp
```

Replace `Ubuntu` with your installed WSL distribution name. The [Toolbox guide](toolbox/README.md) covers processing your own RINEX files, model masks, references, precise ROTI configuration and replay workflows.

## Distribution layout

| Path | Contents |
| --- | --- |
| `app/src/main/` | Android application, shared C++ positioning engine and runtime profiles. |
| `toolbox/` | GNU/CMake CLI, required ctest sources and optional desktop launcher. |
| `apk/` | Signed APK, public signing certificate and identity/hash metadata. |
| `docs/` | English user manual in Word and PDF formats, Android guide and release notes. |
| `Sample_data/` | Three experiments' inputs, reference outputs, original manuscript figures and verification/reproduction script. |
| `util/` | Distribution checksum verifier and advanced recorded-replay helpers. |
| `FILE_LIST.txt`, `FILE_MANIFEST.csv`, `SHA256SUMS.txt` | File inventory, sizes and SHA-256 checksums. |

The three reference output directories are `Redmi_K60Ultra_20261106_V9`, `TOW2_2024_260` and `HKKT_2001_074`. All distributed filenames and authored text are English. Figure 2 retains the original RTK-controller screen, including its original Chinese labels, as a documented source-image exception. Measurement records and the five manuscript PNGs retain their original bytes.

## Documentation, attribution and research provenance

- [English user manual (Word)](docs/RADIX-IonoRes-Spp_User_Manual_EN.docx) and [PDF](docs/RADIX-IonoRes-Spp_User_Manual_EN.pdf).
- [Sample-data guide](Sample_data/README.md), [Toolbox guide](toolbox/README.md), [Android guide](docs/Android.md) and [release notes](docs/RELEASE_NOTES.md).
- [Third-party notices and component licence texts](THIRD_PARTY_NOTICES.md).

The accompanying manuscript is *RADIX-IonoRes-Spp: An open-source toolbox for applying modern ionospheric information in multi-GNSS single point positioning*, revision `IonoRes-Spp_V9(1)_(1).docx`. Its SHA-256 identity is recorded in [RELEASE_INFO.json](RELEASE_INFO.json). Cite the accompanying manuscript when reporting research based on this software and follow the component-specific attribution requirements in the third-party notices.

For reproducible comparisons, retain the release/CLI hashes, complete commands, products and reference coordinates, satellite-set masks and epoch selections. P95 uses linear interpolation at rank `0.95 × (n − 1)` on sorted absolute errors. Report each strategy's availability separately from accuracy over common valid epochs.

`SHA256SUMS.txt` covers every other distributed file, including the CSV manifest. The checksum beside the release ZIP covers the complete archive. Build caches, device-test sources, historical competing reference outputs, private SDK settings, signing keys and passwords are excluded.
