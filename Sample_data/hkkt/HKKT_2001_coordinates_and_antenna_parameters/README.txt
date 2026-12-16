HKKT 2001 coordinate + antenna metadata for Weng et al. (2014) reproduction
==============================================================================
FILES
- HKKT_reference_coordinates.txt: HKKT marker position and installation offset from official site log.
- HKKT_2001_station_parameters.json: machine-readable configuration.
- LEIAT504_NONE_igs01_PCO.txt: historical relative L1/L2 carrier phase center offsets.
- LEIAT504_NONE_igs01_relative_phase_calibration.csv: PCV grid from 90 to 0 deg in 5-deg increments.

OFFICIAL SOURCE FILES (DOWNLOAD DIRECTLY)
- Site log: https://www.geodetic.gov.hk/common/SiteLog/HKKT_log.txt
- 2001-compatible historical relative table: https://files.igs.org/pub/station/general/igs_01.pcv
- Later ANTEX conversion: https://files.igs.org/pub/station/general/igs_01.atx
- IGS product compatibility guidance: https://files.igs.org/pub/resource/pubs/UsingIGSProductsVer21_cor.pdf

CAUTIONS
1. This package contains a manually verified EXTRACT of official source values, not copies of complete official site-log or IGS PCV datasets. To use a full correction in a GNSS processor, download the original official PCV/ANTEX file.
2. Marker XYZ shown as approximate in the official site log at ITRF96, epoch 1998:121. The precision and frame consistency must be established before treating it as 2001 reference truth.
3. Marker->ARP Up 0.0083 m is an INSTALLATION OFFSET, not the L1 0.1093 m / L2 0.1282 m phase center offsets.
4. igs_01.pcv is a RELATIVE CARRIER PHASE correction model. It is NOT a calibration of code group delay. Do NOT blindly add L1/L2 phase PCOs to C1/P1/P2 pseudorange observations. For code-only SPP, first use measured marker->ARP eccentricity and document further assumptions.
5. Original 2001 IGS precise orbit/clock products used relative antenna conventions. Reprocessed products may use absolute ANTEX consistent with the reprocessing frame. Do not mix relative satellite conventions with igs20.atx.
6. 2001 observation data requires independent checking of P1/P2, L1/L2, S1/S2 availability; this package does not provide RINEX data.
