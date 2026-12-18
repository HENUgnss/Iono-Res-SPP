# Sample inputs and reference results

Run commands from the extracted release root. The three public result directories are:

| Case | Output reference | Manuscript |
| --- | --- | --- |
| Redmi K60 Ultra, 2026-11-06 | `outputs/Redmi_K60Ultra_20261106/` | Figure 3 |
| TOW2, 2024 DOY260 | `outputs/TOW2_2024_260/` | Figure 4 |
| HKKT, 2001 DOY074 | `outputs/HKKT_2001_074/` | Figure 5 and Table 2 |

All five original figures and their English captions are under `figure/`, pinned to the manuscript hash in its manifest. Figure 2 intentionally preserves the original Chinese labels on the RTK controller screen; all authored release text and filenames are English.

## Check without a solver

```sh
python3 Sample_data/run_paper_cases.py --case all --check-only
python3 Sample_data/run_paper_cases.py --case all --verify-archived
```

Python 3.9+ standard library is sufficient. The first command checks all 47 sample input files, all per-case reference hashes, precise-product paths and original image hashes. The second independently recalculates the references described below.

## Phone

Original real-time records, Raw/OBS/NAV, session timing, recorded RTCM bytes, archived received GIM products and model results remain in `rt_data/test3/redmi_k60_ultra/2/`. Private connection-only fields were removed from the public session metadata. No original measurement or coordinate CSV was altered.

The reference includes `Fig3_common_epoch_errors.csv.gz`, `Fig3_common_epoch_mask.csv`, `Fig3_statistics.csv`, availability and `reference.json`. The error file retains original ECEF, ground-reduced ECEF, before/after ENU and the fixed 1.08 m reduction. Use the refined ground coordinates in reference.json; the original three-decimal RTK export is also retained as source material. Do not subtract the RTK receiver's height again.

The 4,153 selected epochs run approximately 15:51:07–17:00:19 (UTC+8) and share the same final satellite set across six methods. GPSK / RT-GIM P95 are 10.040478030 / 5.240990190 m. This is a common installation reduction of recorded real-time solutions, not a new solver/live run. The verifier checks all 24,918 selected original coordinates, the ECEF/ENU transformation, masks, P95, component RMSE and relative improvements.

## TOW2

Inputs are under `TOW2/2024/260/`. Outputs include `inputs.json`, SINEX-derived `reference.json`, all nine methods' per-epoch ECEF/errors in `epoch_errors.csv.gz`, the 2,832-epoch `common_epochs.csv`, and `paper_common_statistics.csv`. These data cover both Figure 4(a)'s daily time series and Figure 4(b)'s common-domain P95.

```sh
make -C toolbox -j4
python3 Sample_data/run_paper_cases.py --case tow2 --cli build/ionores-spp-toolbox/ionores-spp
```

Three new product batches are written under a new `build/paper-reproduction/tow2-TIMESTAMP/` directory. Use `--output NEW_DIRECTORY` to change it. New outputs never overwrite the packaged reference. The nine methods are OFF, GPSK, BDGIM, NeQuick-G, NTCM-G, IRTG, UADG, SBAS-M122 and IF12. GPSK / IRTG / IF12 P95 are 10.832286763 / 2.375993611 / 2.646975384 m. The reference ARP already includes 0.0033 m Up.

## HKKT

OBS/NAV, selected P1C1 DCB, precise orbit/clock, ANTEX, measured meteorology and the canonical native configuration remain in `hkkt/`. Configuration product paths resolve from the release root; no outputs/HKKT compatibility directory is needed.

```sh
python3 Sample_data/run_paper_cases.py --case hkkt --cli build/ionores-spp-toolbox/ionores-spp
```

The runner now calculates only the two schemes: elevation+ROTI (profile 4) and elevation (profile 5). Equal rows remain a software capability but are not a third comparison curve.

`paired_epoch_errors.csv` contains 720 epochs for each scheme (1,440 rows), with H/Up errors and identical satellite masks. `common_epochs.csv` identifies the 720-epoch figure window and 180-epoch disturbance subset. `statistics.csv` covers H/Up RMSE, P95 and maxima; `Table2_RMSE.csv` isolates the paper table. `roti_samples.csv` contains all 5,405 valid displayed satellite samples and window counts. Figure 5 is in TECU/min: displayed ROTI = 12 × native 5 s delta-TEC window metric. Native weighting coefficients are unchanged.

For the 00:10–00:25 HKT disturbance, elevation / elevation+ROTI H RMSE are 0.333429518 / 0.312121947 m (6.39% reduction); Up RMSE are 0.778264405 / 0.696833606 m (10.46% reduction). The 720-epoch whole-window metrics are different and are separately labelled. No smoothing, removal of G06 or error-based selection is applied.

## Illustrated instructions

Follow [the illustrated guide](../docs/tutorials/README.md) for building, checking inputs, running the first TOW2 example and finding results. The [user manual](../docs/RADIX-IonoRes-Spp_User_Manual_EN.pdf) explains the complete Android and desktop workflows.
