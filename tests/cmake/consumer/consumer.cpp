// Flies a configuration with the types of a plugin, through an installed Flukt.
#include <flukt/flukt.hpp>

#include <cstdio>
#include <exception>

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: consumer <plugin> <configuration>\n");
        return 64;
    }
    try {
        const flukt::PluginInfo plugin = flukt::load_plugin(argv[1]);
        flukt::Simulation sim = flukt::Simulation::from_file(argv[2]);
        if (!sim.run().finished()) {
            std::fprintf(stderr, "the run failed: %s\n", sim.status().message.c_str());
            return 1;
        }
        std::printf("flukt %s with the plugin %s %s: landed after %.3f s, the airbrake opened %g "
                    "time(s)\n",
                    std::string(flukt::version()).c_str(), plugin.name.c_str(),
                    plugin.version.c_str(), sim.time(), sim.get("airbrake.openings"));
        return sim.get("airbrake.openings") == 1.0 ? 0 : 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
