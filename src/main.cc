#include <app.h>
#include <cli.h>

#include <exception>
#include <iostream>
#include <string>
#include <vector>

// Entry point: dispatches to the headless CLI when CLI flags are present, otherwise runs the GUI.
auto main(int argc, char* argv[]) -> int {
    try {
        if (cli::shouldRunHeadless(argc, argv)) {
            std::vector<std::string> args;
            args.reserve(argc > 1 ? static_cast<size_t>(argc - 1) : 0);
            for (int i = 1; i < argc; ++i) {
                args.emplace_back(argv[i] ? argv[i] : "");
            }
            return cli::runHeadless(args, std::cout, std::cerr);
        }

        App app(argc, argv);
        app.run();
        return app.exitCode();
    } catch (const std::exception& e) {
        std::cerr << "Fatal error: " << e.what() << '\n';
        return 1;
    } catch (...) {
        std::cerr << "Fatal error: unknown exception\n";
        return 1;
    }
}
