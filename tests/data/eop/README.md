# Earth orientation data, in extracts

Extracts of the IERS's files of Earth orientation data, unchanged, for `tests/unit/test_traceability.cpp`. Both were fetched from the IERS's data centre (https://datacenter.iers.org) on 17 November 2026, as `flukt download eop` and `flukt download eop_c04` fetch them.

| File | What it is |
|---|---|
| `finals2000A_extract.all` | Rows of `finals2000A.all`: 24 August to 9 September 2024 (final values), 6 to 18 November 2026 (rapid values, then predictions from 13 November), and one row beyond the predictions, which has only its date. |
| `eop_20_c04_extract.txt` | The header and the rows of `EOP_20_C04_one_file_1962-now.txt` from 24 August to 9 September 2024. |
