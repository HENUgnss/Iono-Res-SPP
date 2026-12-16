# Third-party notices

Project-authored software is licensed under the GNU General Public License, version 3 only ([LICENSE](LICENSE); SPDX: GPL-3.0-only). The project rights holder has authorized this grant. The linked license texts and existing copyright notices continue to apply to their respective third-party components; this notice does not replace or remove them. See [LICENSING.md](LICENSING.md) for software and data scope.

| Component | Included material and terms |
| --- | --- |
| GNSS utilities and navigation decoders | Common routines, ephemeris and RTCM readers, and an adapted Galileo F/NAV decoder. See the [redistribution notice](app/src/main/cpp/third_party/RTKLIB-license.txt) and [F/NAV source record](app/src/main/cpp/third_party/RTKLIB-fnav-provenance.txt). |
| BDGIM | Model routines and constants in `bdgim.cpp` and `bdgim.h`. Copyright 2021 Aerospace Information Research Institute, Chinese Academy of Sciences. The headers specify [GPL version 2](app/src/main/cpp/third_party/GPL-2.0.txt) or later. |
| NeQuick-G, NTCM-G and integrated model coefficients | The maintainer has confirmed GPLv3-compatible authorization for the integrated model implementations and coefficient material. Applicable original notices and external data-provider terms remain in effect; no different license is assigned to third-party datasets by this project-level software grant. |
| Cycle-slip detection and repair | Adapted logic in `ionospp_roti_cycle_slip.cpp` and two reference headers. See the [GPL version 3 text](app/src/main/cpp/third_party/GPL-3.0.txt) and [recorded source hashes](app/src/main/cpp/third_party/roti_cycle_slip/provenance.json). |
| RNXCMP | Modified CRX2RNX 4.1.0 in `ionospp_crx2rnx.cpp`. IonoRes-Spp adapts the decoder to caller-owned streams and library-style error handling. Copyright 2007 Geospatial Information Authority of Japan. See the [included RNXCMP terms](app/src/main/cpp/third_party/RNXCMP-license.txt). |
| Gradle Wrapper | Gradle build bootstrap scripts and wrapper JAR. See the [included Apache 2.0 licence](gradle/wrapper/LICENSE.txt), [Gradle source](https://github.com/gradle/gradle/tree/v9.4.1) and [official checksums](https://gradle.org/release-checksums/). |

The RNXCMP terms require citing Yuki Hatanaka (2008), *A Compression Format and Tools for GNSS Observation Data*, Bulletin of the Geographical Survey Institute 55, pp. 21–30. [GSI Bulletin 55](https://www.gsi.go.jp/ENGLISH/Bulletin55.html)

The GNU build links system zlib. The optional desktop launcher uses the Python standard library and Tk. Android resolves AndroidX, Material Components, Apache Commons Compress and MPAndroidChart through Gradle. Their versions and coordinates are declared in [app/build.gradle](app/build.gradle).
