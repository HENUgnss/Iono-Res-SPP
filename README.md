# RADIX-IonoRes-Spp

**RADIX-IonoRes-Spp (IonoRes-Spp)** is an open-source toolbox for applying modern ionospheric information in multi-GNSS single point positioning (SPP). It processes raw Android GNSS measurements in real time and RINEX observations on the desktop. The Android application and standalone C++17 Toolbox share the same pseudorange positioning engine.

[Quick start](#quick-start) · [Paper experiments](#paper-experiments) · [Build from source](#build-from-source) · [User manual](docs/RADIX-IonoRes-Spp_User_Manual_EN.pdf) · [Releases](https://github.com/HENUgnss/Iono-Res-SPP/releases) · [License](LICENSE)

## Key features

- **Multi-GNSS processing.** Estimate receiver position from GPS, GLONASS, Galileo, BeiDou and QZSS pseudoranges using weighted least squares. Available signals and navigation messages depend on the handset and input data.
- **Modern ionospheric information.** Apply GPS and BeiDou Klobuchar models, BDGIM, NeQuick-G, NTCM-G, GIM/RT-GIM products including IRTG and UADG, and applicable SBAS ionospheric grids. Dual-frequency options include fixed IF12 pairs and adaptive IFLC-Auto selection.
- **Shared-observation strategy comparisons.** Run several strategies on incoming observations and record positions, input traces, satellite sets, availability and failures. Evaluate accuracy using an independent reference and an explicitly defined comparison domain.
- **Elevation- and ROTI-dependent weighting.** Use optional GPS L1/L2 ionosphere-free post-processing with precise products and satellite-specific disturbance information to adjust code-observation weights.
- **Recording and offline processing.** Record raw measurements and RINEX OBS/NAV, convert phone logs, replay recorded sessions, and export positioning results and accuracy statistics as CSV and SVG.
- **Android and desktop interfaces.** Use the Android application, the GNU/CMake command-line Toolbox, or the optional Python/Tk desktop GUI.

Correction-model selection and constellation selection are separate settings. A model is usable only when its required parameters, signals and products are available. NavIC navigation decoding is diagnostic; it does not add NavIC positioning.

## Processing workflow

```mermaid
flowchart TD
    PHONE["Android raw GNSS measurements"] --> PREP["Observation and navigation preparation"]
    RINEX["Recorded RINEX OBS / NAV"] --> PREP
    PRODUCTS["Broadcast parameters, GIM and SBAS products"] --> CORR["Selected ionospheric corrections or IF combinations"]
    PREP --> CORR
    PHASE["GPS carrier phase and precise products"] --> ROTI["Optional QC and ROTI monitoring"]
    ROTI --> WEIGHT["Elevation / ROTI-dependent code weights"]
    CORR --> SPP["Pseudorange SPP: weighted least squares"]
    WEIGHT --> SPP
    SPP --> RESULT["Positions, diagnostics and strategy comparisons"]
    REF["Independent reference coordinates"] --> ERROR["Accuracy statistics and plots"]
    RESULT --> ERROR
```

The Android application forms observations and decodes navigation messages on the device. The desktop Toolbox processes recorded files using the shared numerical core. In the ROTI workflow, carrier phase supports quality control and disturbance monitoring; the position solution remains code-based SPP. The RTK measurements in the phone experiment establish reference coordinates.

## Quick start

### Download the official release

Download the complete **v1.0** distribution from [Releases](https://github.com/HENUgnss/Iono-Res-SPP/releases/tag/v1.0):

| Asset | Purpose |
| --- | --- |
| [RADIX-IonoRes-Spp-main-1.0-FINAL-20261217.zip](https://github.com/HENUgnss/Iono-Res-SPP/releases/download/v1.0/RADIX-IonoRes-Spp-main-1.0-FINAL-20261217.zip) | Source, signed APK, English Word/PDF manual, sample inputs, reference outputs and figures |
| [ZIP SHA-256 file](https://github.com/HENUgnss/Iono-Res-SPP/releases/download/v1.0/RADIX-IonoRes-Spp-main-1.0-FINAL-20261217.zip.sha256) | Checksum for the complete archive |
| [IonoRes-Spp-1.0-release-signed.apk](https://github.com/HENUgnss/Iono-Res-SPP/releases/download/v1.0/IonoRes-Spp-1.0-release-signed.apk) | Android installer, identical to the APK inside the ZIP |

On Linux, verify the ZIP before extraction:

```sh
sha256sum -c RADIX-IonoRes-Spp-main-1.0-FINAL-20261217.zip.sha256
```

On Windows, calculate the hash with PowerShell and compare it with the `.sha256` file:

```powershell
Get-FileHash -LiteralPath 'RADIX-IonoRes-Spp-main-1.0-FINAL-20261217.zip' -Algorithm SHA256
```

The expected ZIP SHA-256 is:

```text
df12343fbbfb40f5fee4023119b28b2308e21bee93415aca1211ca3ec066bd30
```

Extract the ZIP and run commands from `RADIX-IonoRes-Spp-main/`. With **Python 3.9+**, verify the unmodified release and its scientific references:

```sh
python3 util/verify_release.py --strict
python3 Sample_data/run_paper_cases.py --case all --check-only
python3 Sample_data/run_paper_cases.py --case all --verify-v9
```

On Windows, use `python` if that is your Python command. These checks require no solver or network connection. They check the 47 sample inputs and original figures, then independently recalculate the archived statistics. `--verify-archived` is an alias for `--verify-v9`.

The root file inventories and `SHA256SUMS.txt` describe the frozen v1.0 ZIP. Run the strict distribution check in an unmodified extraction of that ZIP. The current `main` branch contains later documentation and licensing updates; use the two `Sample_data` checks above to validate its scientific inputs and reference results.

### Install on Android

Use **Android 7.0 / API 24 or newer** on a handset exposing raw GNSS measurements. Install the signed APK through Android's package installer or Android Platform-Tools:

```sh
adb install -r apk/IonoRes-Spp-1.0-release-signed.apk
```

When downloading only the standalone APK, run the installation command from its download directory using its filename. Open the app and grant precise location access. The application ID is `com.ionores.spp`, versionName is `1.0`, and versionCode is `1`.

The APK has verified v2/v3 signatures. Its SHA-256 is `6db425ee848e84988608272661626026e4dae3b9cee06f92788c0b8370e5d22c`. The public certificate and identity records are in [apk/SIGNING_INFO.json](apk/SIGNING_INFO.json); private signing material is excluded.

[Android build, permissions and processing guide](docs/Android.md)

## Paper experiments

The supplied inputs, reference results and five original figures correspond to **IonoRes-Spp_V9(1)_(1)**. Three reference directories are distributed under `Sample_data/outputs/`.

| Experiment | Reference directory | Comparison and main result |
| --- | --- | --- |
| Redmi K60 Ultra, 6 November 2026 | `Redmi_K60Ultra_20261106_V9/` | Six real-time strategies; 4,153 common epochs with identical final satellite sets. RT-GIM reduced 3D-error P95 from **10.04 m to 5.24 m** (**47.8%**) relative to GPSK. |
| TOW2, 16 September 2024 | `TOW2_2024_260/` | Nine strategies; 2,880 input epochs and 2,832 common valid epochs. 3D-error P95: GPSK **10.83 m**, IRTG **2.38 m**, IF12 **2.65 m**, NeQuick-G **3.45 m**. |
| HKKT, 15–16 March 2001 | `HKKT_2001_074/` | Elevation and elevation+ROTI weighting; 720 paired plot epochs and 180 disturbance epochs. Vertical RMSE fell from **0.778 m to 0.697 m** (**10.46%**); horizontal RMSE improved by **6.39%**. |

![V9 phone experiment: 3D-error ECDF and component RMSE improvements](Sample_data/figure/Fig3.png)

The phone reference evaluates original recorded real-time coordinates using a common 1.08 m installation-height reduction. TOW2 uses the ordinary post-processing policy without the extra 10,000 m² missing-civil-code-DCB variance, retaining the 0.09 m² base term. The HKKT plot expresses ROTI in TECU/min, equal to 12 times the native 5 s delta-TEC standard-deviation metric; the weighting coefficients are unchanged.

The experiments evaluate two complementary uses of ionospheric information: improving delay corrections and adjusting observation weights. In the phone comparison, NeQuick-G and RT-GIM reduced 3D RMSE by 49.8% and 53.1% relative to GPSK. Broadcast models use the received navigation parameters; RT-GIM additionally uses the received map products. HKKT evaluates the weighting approach separately with geodetic GPS observations.

After building the Toolbox, compute new TOW2 positions with:

```sh
python3 Sample_data/run_paper_cases.py --case tow2 \
  --cli build/ionores-spp-toolbox/ionores-spp
```

The runner processes the IGSG, IRTG and UADG batches, forms the nine-method common-success intersection, and writes new results to `build/paper-reproduction/tow2-TIMESTAMP/`. Use `--output NEW_DIRECTORY` to select another unused directory. The packaged reference outputs are preserved.

`--verify-v9` recalculates archived statistics; the command above launches new positioning calculations. The phone example preserves the original real-time session. The HKKT runner processes two V9 weighting schemes; its paired-window statistics are distinct from full-interval summaries.

[Input manifests, reference definitions and HKKT commands](Sample_data/README.md)

## Build from source

### Clone with Git LFS

Three large phone-recording files are stored in Git LFS. Install Git LFS, then clone and fetch their contents:

```sh
git lfs install
git clone https://github.com/HENUgnss/Iono-Res-SPP.git
cd Iono-Res-SPP
git lfs pull
```

Use the named FINAL ZIP from Releases for the complete verified v1.0 distribution. GitHub's automatically generated source archives are separate downloads, and their inclusion of LFS objects depends on repository settings.

### Standalone Toolbox on Linux or WSL

Install GNU g++ with C++17 support, GNU Make and zlib development headers:

```sh
make -C toolbox -j4
build/ionores-spp-toolbox/ionores-spp --version
build/ionores-spp-toolbox/ionores-spp --help
```

Alternatively, use CMake 3.22 or newer:

```sh
cmake -S toolbox -B build/toolbox-cmake \
  -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build build/toolbox-cmake --parallel 4
ctest --test-dir build/toolbox-cmake --output-on-failure
```

For a CMake build, use `build/toolbox-cmake/ionores-spp` in the example commands. The standalone Toolbox does not require the Android SDK or JNI.

### Android APK

Follow [docs/Android.md](docs/Android.md) for the JDK, SDK, NDK and CMake versions. Build a debug APK with the included Gradle Wrapper:

```powershell
.\gradlew.bat :app:assembleDebug
```

On Linux or WSL, use `sh ./gradlew :app:assembleDebug`. The debug APK is written to `app/build/outputs/apk/debug/app-debug.apk` and uses a different signing identity from the official release APK.

### Optional desktop GUI

With Python 3.9+ and Tkinter:

```sh
python3 toolbox/gui.py --cli build/ionores-spp-toolbox/ionores-spp
```

On Windows, the GUI can invoke a WSL-built executable:

```powershell
python toolbox/gui.py --wsl Ubuntu --cli build/ionores-spp-toolbox/ionores-spp
```

Replace `Ubuntu` with the installed WSL distribution name.

## Process other observations

Run the Toolbox from the project root, supply the matching OBS/NAV files, and choose the required model mask and products. For example, a basic OFF-strategy run on Linux or WSL is:

```sh
mkdir -p build/my-spp
build/ionores-spp-toolbox/ionores-spp post \
  --obs path/to/input.obs.rnx --nav path/to/input.nav.rnx \
  --model-mask 0x1 --output build/my-spp/positions.csv
```

Add independent reference coordinates or a supported reference file to evaluate errors. For smartphone RINEX, preserve the exact OBS bytes and its associated `.if12meta` companion. For GPS elevation/ROTI weighting, provide the complete precise-product configuration, matching DCB products and meteorology described in the sample guide.

[Model masks, reference formats, precise ROTI and replay workflows](toolbox/README.md)

## Repository structure and documentation

| Path | Contents |
| --- | --- |
| `app/src/main/java/` | Android user interface, recording and processing integration |
| `app/src/main/cpp/` | Shared C++17 numerical core, GNSS decoders and JNI adapters |
| `toolbox/` | GNU/CMake CLI, ctest sources and Python/Tk GUI |
| `Sample_data/` | Manuscript inputs, three reference cases, five original figures and verification/reproduction runner |
| `apk/` | Signed APK, public certificate and signing metadata |
| `docs/` | English Word/PDF manual, Android guide and v1.0 release notes |
| `util/` | Frozen-release checksum verifier and advanced replay helpers |
| `LICENSE`, `LICENSING.md`, `THIRD_PARTY_NOTICES.md` | Project software license, scope and third-party terms |

All authored repository documentation and filenames are English. The original RTK-controller screenshot in Figure 2 retains its Chinese labels. The manuscript figures and scientific measurement records retain their original bytes.

[User manual (PDF)](docs/RADIX-IonoRes-Spp_User_Manual_EN.pdf) · [User manual (Word)](docs/RADIX-IonoRes-Spp_User_Manual_EN.docx) · [Sample-data guide](Sample_data/README.md) · [Release provenance](docs/RELEASE_NOTES.md)

## Citation

When reporting research based on this software, identify **RADIX-IonoRes-Spp**, the [repository URL](https://github.com/HENUgnss/Iono-Res-SPP), and the release version or commit hash. The accompanying manuscript is *RADIX-IonoRes-Spp: An open-source toolbox for applying modern ionospheric information in multi-GNSS single point positioning*, revision `IonoRes-Spp_V9(1)_(1).docx`. Bibliographic details can be added when published; the supplied manuscript identity is recorded in [RELEASE_INFO.json](RELEASE_INFO.json).

Retain the products, references, commands, epoch selections and satellite masks used in each comparison. Follow the applicable third-party attribution requirements, including the Hatanaka (2008) reference for modified or combined RNXCMP software.

## License and data terms

Project-authored software is licensed under the [GNU General Public License, version 3 only](LICENSE) (**GPL-3.0-only**). Third-party components retain their original copyright notices and terms; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

The software license does not itself relicense external observations, satellite products, coefficient datasets or manuscript figures. Consult the terms of the respective providers and rights holders. [LICENSING.md](LICENSING.md) defines the scope of the project license and its relationship to the unchanged v1.0 release assets.

## Contact and support

For bug reports, reproducibility questions or feature requests, open an [issue](https://github.com/HENUgnss/Iono-Res-SPP/issues). Include the release or commit, platform, command or processing settings, relevant logs and a minimal example when available. Remove credentials and private connection information before sharing a report.
Tencent QQ group · (Chinese-language support) 2868318672@qq.com
