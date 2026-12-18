# Illustrated build and first-run guide

Run commands from the project root. Keep the case and spelling of filenames. On Windows, execute Bash commands inside WSL; use Windows Python only for the desktop launcher or Python-only reference checks. The [English user manual](../RADIX-IonoRes-Spp_User_Manual_EN.pdf) explains every option used below.

The diagrams show commands and control sequences. Android images are actual recorded English interface screens. The surrounding text explains their operation. Displayed session values are illustrative and separate from the bundled reference experiment. No diagram is presented as a terminal screenshot.

## 1. Obtain the complete inputs

If cloning the repository, install Git LFS, then run:

```sh
git clone https://github.com/HENUgnss/Iono-Res-SPP.git
cd Iono-Res-SPP
git lfs install --local
git lfs pull
```

If using the complete distribution ZIP instead, extract it and open a terminal in its root. The published initial-release ZIP retains its original manual, directory names and inventory. Use the instructions included with the source snapshot you are running.

![Operating routes](../images/01-operating-routes.png)

## 2. Build the command-line Toolbox

Linux/WSL needs a C++17 compiler, GNU Make and the zlib development package. On Ubuntu:

```sh
sudo apt-get update
sudo apt-get install g++ make zlib1g-dev
make -C toolbox -j4
build/ionores-spp-toolbox/ionores-spp --version
build/ionores-spp-toolbox/ionores-spp --help
sha256sum build/ionores-spp-toolbox/ionores-spp
```

![GNU Make build](../images/02-make-build.png)

For CMake 3.22 or newer:

```sh
cmake -S toolbox -B build/toolbox-cmake \
  -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build build/toolbox-cmake --parallel 4
ctest --test-dir build/toolbox-cmake --output-on-failure
build/toolbox-cmake/ionores-spp --version
```

Use `build/toolbox-cmake/ionores-spp` in later `--cli` arguments if you choose CMake.

![CMake build and tests](../images/03-cmake-build.png)

## 3. Check the inputs and archived statistics

```sh
python3 Sample_data/run_paper_cases.py --case all --check-only
python3 Sample_data/run_paper_cases.py --case all --verify-archived
```

Both commands require only Python 3.9+ and its standard library. On Windows, `python` may be the appropriate executable name. The first checks 47 inputs, scientific reference hashes and five original figures. The second independently recalculates the recorded statistics. A successful command exits with status 0. Neither command computes new positions.

![Sample verification](../images/05-check-samples.png)

## 4. Compute new OFF and IF12 positions at TOW2

The supplied first-run script contains the complete Section 3.2 command, including the three selected DCB files and TOW2 antenna reference coordinates:

```sh
sh docs/tutorials/run_tow2_first.sh
```

The default output is `build/manual-tow2-if-01/`. An existing output directory is rejected. To select another executable and a new result directory:

```sh
sh docs/tutorials/run_tow2_first.sh \
  build/toolbox-cmake/ionores-spp build/my-tow2-run-02
```

![First TOW2 run](../images/06-first-tow2-run.png)

Open `plot.svg` in a browser. Inspect `positions.csv`, `errors.csv`, `summary.csv` and `common.csv`. Successful position rows require a positive status, zero failure code, an empty error message and finite XYZ. Error statistics additionally require a matched reference. Do not replace failed or unmatched records with zero errors.

The recorded tutorial produced 5,760 position/error rows across OFF and IF12, with 2,880 common epochs. Its comparison domain differs from the complete nine-method reference.

![Recorded first-run errors](../images/07-first-run-results.png)

## 5. Use the optional desktop interface

Python 3.9+ with Tkinter is required. In PowerShell from the Windows project root:

```powershell
python toolbox/gui.py --wsl Ubuntu --cli build/ionores-spp-toolbox/ionores-spp
```

On Linux with a graphical display:

```sh
python3 toolbox/gui.py --cli build/ionores-spp-toolbox/ionores-spp
```

Press **Load TOW2 paper sample**, review the four input/settings tabs and choose a new output directory. Press **Run**, inspect **Run log**, and wait for **Finished**. Double-click saved results under **Output files**. This GUI sample processes one IGSG batch.

![Desktop GUI control map](../images/12-desktop-gui-workflow.png)

## 6. Run or verify the complete reference experiments

```sh
# New TOW2 positions, all three product batches
python3 Sample_data/run_paper_cases.py --case tow2 \
  --cli build/ionores-spp-toolbox/ionores-spp

# Original recorded smartphone results; no new live session
python3 Sample_data/run_paper_cases.py --case phone --verify-archived

# New HKKT calculations with both weighting schemes
python3 Sample_data/run_paper_cases.py --case hkkt \
  --cli build/ionores-spp-toolbox/ionores-spp
```

New case-runner results go to `build/paper-reproduction/CASE-TIMESTAMP/`; the runner prints the actual directory. Use `--output NEW_DIRECTORY` to choose another unused destination. Bundled references remain under `Sample_data/outputs/`. See [sample definitions and expected values](../../Sample_data/README.md).

![Complete TOW2 comparison](../images/11-tow2-comparison.png)

![Phone reference validation](../images/13-phone-reference.png)

![HKKT weighting workflow](../images/14-hkkt-workflow.png)

## 7. Install or build the Android application

Install the official signed package on an authorized Android 7.0/API 24+ device:

```sh
adb install -r apk/IonoRes-Spp-1.0-release-signed.apk
```

Its SHA-256 and public signing certificate are recorded in [SIGNING_INFO.json](../../apk/SIGNING_INFO.json). A physical phone exposing raw GNSS measurements is required for live acquisition. The Toolbox and an emulator cannot establish physical-phone GNSS compatibility.

For a source build, configure the SDK/JDK/NDK versions listed in manual Section 2.5 and [Android.md](../Android.md), then run the Wrapper:

```powershell
.\gradlew.bat :app:assembleDebug
```

The debug APK is `app/build/outputs/apk/debug/app-debug.apk`. Its signer differs from the official APK. `:app:assembleRelease` creates an unsigned APK requiring your own publisher key.

![Android build and installation](../images/04-android-build.png)

Open **GNSS log** to receive and inspect observations/navigation, and enable OBS/NAV export before starting a raw log. Use **Realtime** for live SPP, settings and result recording. The shown Stop buttons indicate active operations. Stop the operations normally before exporting their files.

![Android real-time screen](../images/08-android-realtime.png)

![Android logging screens](../images/09-android-log.png)

Use **Post-process** for files. Select OBS first, then supporting files. **Start calculation** returns the first successful position; **Show Charts → Strategy comparison → Calculate** computes a time series. Retain the export directory and check saved CSV files independently of chart display.

![Android file processing](../images/10-android-postprocess.png)
