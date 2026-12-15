#include <flukt/core/error.hpp>
#include <flukt/frames/jpl.hpp>
#include <flukt/frames/orientation.hpp>
#include <flukt/io/downloads.hpp>
#include <flukt/models/space_weather.hpp>

namespace flukt {

const std::vector<DataFile>& data_files() {
    static const std::vector<DataFile> files{
        {"de440s", "de440s.bsp",
         "https://naif.jpl.nasa.gov/pub/naif/generic_kernels/spk/planets/de440s.bsp",
         "JPL's DE440 ephemerides of the Sun, the Moon and the planets, 1849 to 2150 (32 MB)",
         "spk"},
        {"de440", "de440.bsp",
         "https://naif.jpl.nasa.gov/pub/naif/generic_kernels/spk/planets/de440.bsp",
         "JPL's DE440 ephemerides, 1550 to 2650 (114 MB)", "spk"},
        {"moon", "moon_pa_de440_200625.bpc",
         "https://naif.jpl.nasa.gov/pub/naif/generic_kernels/pck/moon_pa_de440_200625.bpc",
         "JPL's orientation of the Moon from DE440, with its librations (13 MB)", "pck"},
        {"eop", "finals2000A.all", "https://datacenter.iers.org/data/9/finals2000A.all",
         "The IERS's Earth orientation data: final values since 1973, then rapid values and a "
         "year of predictions; updated daily (4 MB)",
         "eop"},
        {"eop_c04", "EOP_20_C04_one_file_1962-now.txt",
         "https://datacenter.iers.org/data/latestVersion/EOP_20_C04_one_file_1962-now.txt",
         "The IERS's final Earth orientation data since 1962 (EOP 20 C04), some weeks behind "
         "(5 MB)",
         "eop"},
        {"fes2004", "fes2004_Cnm-Snm.dat",
         "https://iers-conventions.obspm.fr/conventions/content/chapter6/additional_info/"
         "tidemodels/fes2004_Cnm-Snm.dat",
         "The ocean tides of FES2004 as IERS Conventions (2010) give them, to degree 100 (4 MB)",
         "ocean_tides"},
        {"space_weather", "SW-All.csv", "https://celestrak.org/SpaceData/SW-All.csv",
         "CelesTrak's space weather: solar flux and geomagnetic indices by day since 1957, with "
         "predictions; updated daily (3 MB)",
         "space_weather"},
    };
    return files;
}

const DataFile* find_data_file(std::string_view name) {
    for (const DataFile& f : data_files()) {
        if (f.name == name || f.file == name) {
            return &f;
        }
    }
    return nullptr;
}

void check_data_file(const DataFile& file, const std::string& content) {
    if (file.kind == "spk") {
        const JplEphemeris check(content, file.file);
    } else if (file.kind == "pck") {
        const JplOrientation check(content, file.file);
    } else if (file.kind == "space_weather") {
        SpaceWeather::parse_celestrak(content);
    } else if (file.kind == "eop") {
        read_earth_orientation(content);
    } else if (content.find("Doodson Darw") == std::string::npos) {
        throw Error("it is not the IERS file of ocean tide coefficients");
    }
}

} // namespace flukt
