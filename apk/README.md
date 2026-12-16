# Signed Android application

Install `IonoRes-Spp-1.0-release-signed.apk` on Android 7.0/API 24 or newer with raw GNSS measurement support. Package: `com.ionores.spp`, version 1.0 (code 1). For an authorized adb device, run from the package root:

```sh
adb install -r apk/IonoRes-Spp-1.0-release-signed.apk
```

The APK has one independent RSA-4096 signer. APK v2/v3 signatures and ZIP alignment were verified. Certificate SHA-256: `b2d5f0f44f531a313c0d571e16345832d6db7c254adf86aa6d725cbfa0a16b2f`. The PEM is a public certificate; no private key or password is included. APK SHA-256 and certificate details are in `SIGNING_INFO.json` and the root checksum list. A differently signed existing installation may need a separate device or an explicit migration plan. No device install or store upload is claimed by this package.

The English revision rebuilds the same application version with English metadata-verification messages and English/default Android resource locales. Its APK hash is updated in SIGNING_INFO.json; the publisher certificate is unchanged. All 992 signed payload entries match this revision's unsigned APK. The preceding APK hash is retained in metadata for provenance and is not the current download hash.
