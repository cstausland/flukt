# Space weather, in an extract

| File | What it is |
|---|---|
| `sw_2024_may.csv` | The rows of CelesTrak's space weather file `SW-All.csv` (https://celestrak.org/SpaceData/, fetched on 16 November 2026) from 28 April to 31 May 2024, unchanged. It spans the great geomagnetic storm of 10 and 11 May 2024, when the 3-hour ap reached 400. |

CelesTrak compiles the file from the geomagnetic indices of GFZ Potsdam (Matzka et al., "The geomagnetic Kp index and derived indices of geomagnetic activity", Space Weather 19, 2021; licensed CC BY 4.0) and the solar flux F10.7 measured by the National Research Council of Canada at Penticton. `flukt download space_weather` fetches the whole file, which CelesTrak updates daily.
