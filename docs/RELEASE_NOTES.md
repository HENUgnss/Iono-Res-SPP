# Release 1.0: English distribution and references

Distribution date: 17 December 2026. English user manual: illustrated edition aligned with the distributed source and sample experiments. Application: `com.ionores.spp`, versionName 1.0, versionCode 1, minimum API 24.

## Scientific purpose and implementation

RADIX-IonoRes-Spp applies modern broadcast ionospheric models and real-time global ionospheric maps directly to Android raw GNSS measurements. Shared-observation strategy comparison and a common C++ pseudorange engine connect real-time Android experiments with standalone RINEX post-processing. GPS L1/L2 ionosphere-free processing additionally supports elevation- and ROTI-dependent weighting with frozen precise products.

The reference manuscript is *RADIX-IonoRes-Spp: An open-source toolbox for applying modern ionospheric information in multi-GNSS single point positioning*, SHA-256 `f51087bb4c7c1df83a8159f3dffa4a5f0cf73650ae6af08c6c5ca872040efdb6`. Its numerical experiments, software capabilities and the distinction between correction models and constellation selection guide the README and English manual. The current source tree is licensed under GPL-3.0-only as described in [LICENSING.md](../LICENSING.md); third-party terms remain applicable. The previously published release assets are unchanged.

## English-language changes

- The README now explains the research purpose, capabilities, measured results, installation, builds and reproduction workflow.
- The included English manual, `RADIX-IonoRes-Spp_User_Manual_EN.docx`, uses the supplied Word edition. Its chapter structure, 13 equations, styles and numbering are retained. TOW2 P95, phone installation-height reduction, HKKT two-scheme processing, package validation and signing references are aligned with this distribution and the named experiment references. Earlier manual editions remain only in the publisher's historical archive.
- The sample-directory component is now `redmi_k60_ultra`. The 47 input files retain their previous bytes and content hashes; the manifest's paths were updated.
- Two metadata-identity exception messages in `ObservationMetadata.java` were translated to English. `app/build.gradle` filters packaged Android resource locales to English. These are the only application source/build changes; the numerical C++ core and runtime profiles are unchanged.
- All five manuscript PNGs retain their original bytes. By explicit publisher instruction, the original GNSS RTK-controller screen in Figure 2 retains its Chinese labels. Captions and surrounding documentation are English. This exception preserves the original measurement setup image.

Third-party Unicode domain-name matching tables in compiled dependencies remain program data; they are not translated UI messages. The APK has English application messages and English/default language resources. Original measurement fields, international names and scientific notation retain their data meaning.

## Signed Android APK

The English APK was rebuilt from the distributed source with Gradle Wrapper 9.4.1 and Android Gradle Plugin 9.2.1. It was signed using the original publisher's RSA-4096 key. No replacement key was generated. APK v2/v3 signatures, the certificate identity and 16 KB ZIP alignment passed verification. All 992 signed ZIP payload entries match the new unsigned English APK byte for byte.

APK SHA-256: `6db425ee848e84988608272661626026e4dae3b9cee06f92788c0b8370e5d22c`.

Signer certificate SHA-256: `b2d5f0f44f531a313c0d571e16345832d6db7c254adf86aa6d725cbfa0a16b2f`.

The signed APK differs from the preceding language-mixed APK; the signing identity is the same. Public records and certificate are under `apk/`. Private signing material, passwords and local Android SDK configuration are excluded. No device installation, new live recording or store upload is claimed.

## reference definitions

| Case | Reference definition |
| --- | --- |
| Redmi K60 Ultra / Figure 3 | 4,153 selected epochs, six real-time strategies, identical final satellite sets. Original ECEF coordinates are reduced by a common ENU installation offset of (0, 0, 1.08) m. Ground ECEF is (-2116839.650181, 4795565.416529, 3621415.112726) m. The measured slant distance is approximated as vertical under near-level centered mounting; antenna offset and horizontal lever arm were not independently calibrated. The RTK receiver height is not subtracted again. |
| TOW2 / Figure 4 | 25,920 rows for nine methods, 2,880 input epochs per method, 2,832 common successes. The ordinary post-processing policy omits the extra 10,000 m² missing-civil-code-DCB variance; the 0.09 m² base term remains. The antenna reference point already includes 0.0033 m Up. |
| HKKT / Figure 5 and Table 2 | Two schemes, elevation and elevation+ROTI. The 720-epoch plot window is 23:25 on 15 March to 00:25 on 16 March 2001, HKT (UTC+8), end excluded. The 180-epoch disturbance window is 00:10–00:25. Both schemes use identical satellite masks; G06 is retained. Station coordinates use ITRF96 at coordinate epoch 1998:121. |

The native ROTI weighting metric is the population standard deviation of 5 s delta STEC over a trailing 300 s valid-pair window, in TECU, requiring at least 24 pairs. The plot is rate-based ROTI in TECU/min and is exactly 12 times that metric. Native thresholds 0.1/0.25/0.5 TECU therefore correspond to 1.2/3/6 TECU/min. Display conversion does not change the weighting coefficients; a valid window need not be a complete gap-free 5 min sequence.

## Verification

`--check-only` checks all 47 input hashes and sizes, each reference manifest, HKKT product paths, all five figure hashes and their captions. `--verify-archived` independently checks the phone ECEF/ENU reduction against 24,918 original real-time coordinates, the TOW2 nine-method intersection and P95, and HKKT's paired errors, disturbance statistics and ROTI scaling.

The accepted GNU/CMake core, four ctest cases and GUI-to-WSL path remain unchanged. The revised case runner was exercised with the distributed TOW2 inputs: all three product batches completed, and 25,920 position rows, 25,920 error rows, the 2,832-epoch intersection and all nine P95 values matched the references exactly. New logs and temporary files remain outside this distribution. No new full-day HKKT solve or smartphone field experiment was performed for the English revision.

The source snapshot contains three reference output directories and five original figures. Current source inventories and SHA-256 records cover each distributed payload file, excluding Git metadata and generated build files. The original published release retains its own unchanged inventory. Windows verification uses extended paths so received IONEX products are included even in deep extraction locations. See [the sample guide](../Sample_data/README.md) and [the English manual](RADIX-IonoRes-Spp_User_Manual_EN.docx).

The supplied English Word manual has been aligned with this source snapshot and the bundled experiments. The [Word manual](RADIX-IonoRes-Spp_User_Manual_EN.docx) and [PDF manual](RADIX-IonoRes-Spp_User_Manual_EN.pdf) include 14 instructional figures and retain all 13 original equations. The PDF is exported from the final Word document and checked page by page. The Chapter 3 OFF/IF12 tutorial completed successfully with 5,760 position rows and 5,760 error rows across 2,880 epochs.

## Illustrated manual and public sample names

The current source tree updates manual Section 1.4 to GPL-3.0-only and a software citation. Fourteen figures cover operating routes, GNU Make/CMake and Android builds, input/archive checks, the first TOW2 calculation and output plot, Android reception and positioning, desktop controls and the three reference cases. The [illustrated guide](tutorials/README.md) provides copyable commands and a first-run shell script. Real phone screenshots illustrate a separate recorded session; diagrams are identified as instructional graphics.

Public documentation and output names identify experiments by device, station and date. The phone reference is `Sample_data/outputs/Redmi_K60Ultra_20261106/`. The public archive-check command is `--verify-archived`. Original scientific input files, numeric result files, the five paper figures and the signed APK retain their content. The published `v1.0` tag and release attachments are unchanged.
