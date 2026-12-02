// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "ui/MainWindow.h"
#include "DMIS/DMIS53Parser.h"
#include <QApplication>
#include <iostream>
#include <cstring>

int main(int argc, char* argv[]) {
    // Check for --test-dmis command line flag
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--test-dmis") == 0) {
            std::cout << "Executing DMIS 5.3 parser unit tests (--test-dmis flag detected)...\n";
            try {
                if (!OpenCMM::DMIS53Parser::runSelfTest()) {
                    std::cerr << "DMIS 5.3 Test Failure: self-test assertions failed.\n";
                    return 1;
                }
                std::cout << "All DMIS 5.3 tests passed successfully.\n";
                return 0;
            }
            catch (const std::exception& e) {
                std::cerr << "DMIS 5.3 Test Failure: " << e.what() << "\n";
                return 1;
            }
        }
    }

    // Normal application startup
    QApplication app(argc, argv);

    OpenCMM::MainWindow mainWindow;
    mainWindow.show();

    return app.exec();
}