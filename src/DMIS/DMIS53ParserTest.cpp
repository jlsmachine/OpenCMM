// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "DMIS/DMIS53Parser.h"
#include "DMIS/ChFileParser.h"
#include <QDir>
#include <QFile>
#include <QTemporaryDir>
#include <iostream>
#include <cstring>

int main(int argc, char* argv[]) {
    bool runTestFlag = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--test-dmis") == 0) {
            runTestFlag = true;
            break;
        }
    }

    if (!runTestFlag) {
        std::cerr << "Usage: dmis_parser_test --test-dmis" << std::endl;
        return 2;
    }

    std::cout << "[OpenCMM Test Runner] Running DMIS 5.3 & CHF parser validation..." << std::endl;
    bool passed = OpenCMM::DMIS53Parser::runSelfTest();

    // Verify ChFileParser trims whitespace before stripping enclosing quotes
    {
        QTemporaryDir tmpDir;
        if (!tmpDir.isValid()) {
            std::cerr << "[FAILURE] Could not create temp dir for ChFileParser test." << std::endl;
            return 1;
        }
        const QString chfPath = tmpDir.filePath("test.chf");
        QFile f(chfPath);
        if (f.open(QIODevice::WriteOnly | QIODevice::Text)) {
            f.write(
                "CHFILE/TEST_CMM\n"
                "ALGDEF/CODE\n"
                "101, 'Least Squares'  \n"
                "102,   'Min Zone' \n"
                "ENDAT\n"
                "ERROR/CODE\n"
                "500, 'Probe Overtravel'\n"
                "ENDAT\n"
                "QIF_SUPPORT = TRUE\n"
                "QPID_SUPPORT = TRUE\n"
                "MAX_IDENTIFIER_LENGTH = 64\n"
            );
            f.close();
        }
        const auto prof = OpenCMM::ChFileParser::loadCheckmasterProfile(chfPath.toStdString());
        if (prof.profileType != "TEST_CMM" ||
            prof.algDefs.count(101) == 0 || prof.algDefs.at(101) != "Least Squares" ||
            prof.algDefs.count(102) == 0 || prof.algDefs.at(102) != "Min Zone" ||
            prof.errorCodes.count(500) == 0 || prof.errorCodes.at(500) != "Probe Overtravel" ||
            !prof.supportsQif || !prof.supportsQpId || prof.maxIdentifierLength != 64) {
            std::cerr << "[FAILURE] ChFileParser quote/trim validation failed." << std::endl;
            passed = false;
        }
    }

    if (passed) {
        std::cout << "[SUCCESS] DMIS 5.3 & CHF validation tests passed successfully!" << std::endl;
        return 0;
    }

    std::cerr << "[FAILURE] DMIS 5.3 / CHF validation tests failed." << std::endl;
    return 1;
}