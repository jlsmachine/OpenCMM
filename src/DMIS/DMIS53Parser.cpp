// Copyright (C) 2026 JLS Machine LLC
// SPDX-License-Identifier: GPL-3.0-or-later

#include "dmis/DMIS53Parser.h"
#include <vector>
#include <sstream>
#include <fstream>
#include <unordered_map>
#include <algorithm>
#include <stdexcept>
#include <cctype>
#include <cmath>

namespace OpenCMM {
    namespace {
        std::string trimStr(const std::string& s) {
            auto start = std::find_if_not(s.begin(), s.end(), [](unsigned char c) { return std::isspace(c); });
            auto end = std::find_if_not(s.rbegin(), s.rend(), [](unsigned char c) { return std::isspace(c); }).base();
            return (start < end) ? std::string(start, end) : std::string();
        }

        std::string toUpperStr(std::string s) {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            return s;
        }

        std::string unquoteStr(const std::string& val) {
            std::string t = trimStr(val);
            if (t.length() >= 2 && ((t.front() == '\'' && t.back() == '\'') || (t.front() == '"' && t.back() == '"'))) {
                return t.substr(1, t.length() - 2);
            }
            return t;
        }

        std::string extractParenLabel(const std::string& token, const std::string& prefix) {
            std::string t = trimStr(token);
            std::string u = toUpperStr(t);
            std::string p = toUpperStr(prefix) + "(";
            if (u.rfind(p, 0) == 0 && !u.empty() && u.back() == ')') {
                if (t.size() <= p.size() + 1) return std::string();
                return trimStr(t.substr(p.size(), t.size() - p.size() - 1));
            }
            return t;
        }

        std::string extractFeatureLabel(const std::string& token) {
            std::string t = trimStr(token);
            std::string u = toUpperStr(t);
            if (u.rfind("F(", 0) == 0) return extractParenLabel(t, "F");
            if (u.rfind("FA(", 0) == 0) return extractParenLabel(t, "FA");
            return t;
        }

        std::vector<std::string> splitCsvRespectingQuotes(const std::string& s) {
            std::vector<std::string> out;
            std::string cur;
            bool inQuotes = false;
            int parenDepth = 0;
            for (char c : s) {
                if (c == '\'') {
                    inQuotes = !inQuotes;
                    cur += c;
                }
                else if (!inQuotes && c == '(') {
                    parenDepth++;
                    cur += c;
                }
                else if (!inQuotes && c == ')') {
                    if (parenDepth > 0) parenDepth--;
                    cur += c;
                }
                else if (!inQuotes && parenDepth == 0 && c == ',') {
                    out.push_back(trimStr(cur));
                    cur.clear();
                }
                else {
                    cur += c;
                }
            }
            if (!cur.empty()) {
                out.push_back(trimStr(cur));
            }
            return out;
        }

        std::string stripInlineComment(const std::string& s) {
            bool inSingle = false;
            bool inDouble = false;
            for (size_t i = 0; i + 1 < s.size(); ++i) {
                if (s[i] == '\'' && !inDouble) {
                    inSingle = !inSingle;
                }
                else if (s[i] == '"' && !inSingle) {
                    inDouble = !inDouble;
                }
                else if (!inSingle && !inDouble && s[i] == '$' && s[i + 1] == '$') {
                    return trimStr(s.substr(0, i));
                }
            }
            return s;
        }

        bool tryParseDouble(const std::string& s, double& outVal) {
            const std::string trimmed = trimStr(s);
            if (trimmed.empty()) return false;
            try {
                size_t idx = 0;
                double v = std::stod(trimmed, &idx);
                if (idx == trimmed.size() && std::isfinite(v)) {
                    outVal = v;
                    return true;
                }
            }
            catch (...) {}
            return false;
        }
    }

    DMIS53Parser::DMIS53Parser() = default;
    DMIS53Parser::~DMIS53Parser() = default;

    bool DMIS53Parser::runSelfTest() {
        try {
            // 1. 64-character identifier boundary
            const std::string ok64(64, 'A');
            if (validateAndTrimIdentifier("  " + ok64 + "  ") != ok64) return false;

            bool threwOn65 = false;
            try {
                validateAndTrimIdentifier(std::string(65, 'B'));
            }
            catch (const std::runtime_error&) {
                threwOn65 = true;
            }
            if (!threwOn65) return false;

            // 2. Case-insensitive REFID/ with >64-char quoted payload
            const std::string longPayload = "urn:qif:example:very-long-external-persistent-identifier-exceeding-64-chars-123456";
            RefIdMapping ref = parseRefIdStatement("refid/F(BORE_1), qif, 'QPId', '" + longPayload + "'");
            if (ref.targetObject != "F(BORE_1)" || ref.idType != "QIF" || ref.valueOrObjId != longPayload) {
                return false;
            }

            // 3. Full program with UNITS/INCH, $ line continuation, inline $$ comment, DATDEF/DATSET
            const std::string sampleDmis =
                "FILNAM/'TEST_PART', 05.3\n"
                "UNITS/INCH, ANGDEC\n"
                "REFID/F(DAT_A), QIF, 'QPId', 'UUID-A'\n"
                "F(DAT_A) = FEAT/PLANE, CART, 0.0, 0.0, 1.0, $\n"
                "  0.0, 0.0, 1.0 $$ inline comment\n"
                "MEAS/PLANE, F(DAT_A), 3\n"
                "  PTMEAS/CART, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0\n"
                "  PTMEAS/CART, 1.0, 0.0, 1.0, 0.0, 0.0, 1.0\n"
                "  PTMEAS/CART, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0\n"
                "ENDMES\n"
                "DATDEF/F(DAT_A), DAT(A)\n"
                "F(DAT_B) = FEAT/LINE, UNBND, CART, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0\n"
                "DATDEF/F(DAT_B), DAT(B)\n"
                "F(DAT_C) = FEAT/CIRCLE, INNER, CART, 2.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.5\n"
                "DATDEF/F(DAT_C), DAT(C)\n"
                "DATSET/DAT(A), ZDIR, ZORIG, DAT(B), XDIR, YORIG, DAT(C), XORIG\n";

            DmisProgramData prog = parseDmisProgramText(sampleDmis);
            if (!prog.valid || prog.partName != "TEST_PART" || prog.units != "INCH") return false;
            if (prog.features.size() != 3) return false;
            if (std::abs(prog.features[0].nomZ - 25.4) > 1e-6) return false;
            if (std::abs(prog.features[2].nominalDiameter - 12.7) > 1e-6) return false;
            if (prog.features[0].refId != "UUID-A") return false;
            if (!prog.datumAlignment.has321Alignment || prog.datumAlignment.primaryFeatureLabel != "DAT_A") return false;

            // 4. Graceful error return (no uncaught exception) on >64-char feature label
            const std::string badIdentDmis =
                "F(" + std::string(70, 'X') + ") = FEAT/PLANE, CART, 0, 0, 0, 0, 0, 1\n";
            DmisProgramData badProg = parseDmisProgramText(badIdentDmis);
            if (badProg.valid || badProg.errorMessage.empty()) return false;

            // 5. Reject NaN/Inf and trailing numeric garbage
            double parsedVal = 0.0;
            if (tryParseDouble("NaN", parsedVal)) return false;
            if (tryParseDouble("Inf", parsedVal)) return false;
            if (tryParseDouble("12.5mm", parsedVal)) return false;
            if (!tryParseDouble(" -12.5 ", parsedVal) || std::abs(parsedVal + 12.5) > 1e-9) return false;

            return true;
        }
        catch (...) {
            return false;
        }
    }

    std::string DMIS53Parser::validateAndTrimIdentifier(const std::string& rawIdent) {
        std::string ident = trimStr(rawIdent);
        if (ident.length() > 64) {
            throw std::runtime_error("DMIS 5.3 Error: Identifier exceeds the maximum 64-character limit: " + ident);
        }
        return ident;
    }

    RefIdMapping DMIS53Parser::parseRefIdStatement(const std::string& statement) {
        const std::string trimmed = trimStr(statement);
        const std::string upper = toUpperStr(trimmed);
        if (upper.rfind("REFID/", 0) != 0) {
            throw std::invalid_argument("Not a valid REFID statement.");
        }

        std::string argsStr = trimmed.substr(6);
        std::vector<std::string> tokens = splitCsvRespectingQuotes(argsStr);
        if (tokens.size() < 4) {
            throw std::runtime_error("Syntax Error: Insufficient parameters in REFID statement.");
        }

        RefIdMapping mapping;
        mapping.targetObject = validateAndTrimIdentifier(tokens[0]);
        mapping.idType = toUpperStr(trimStr(tokens[1]));

        if (mapping.idType == "NAME" || mapping.idType == "QIF") {
            mapping.keyOrDocId = unquoteStr(tokens[2]);
            mapping.valueOrObjId = unquoteStr(tokens[3]);
        }
        else {
            throw std::runtime_error("Syntax Error: Unknown REFID mode or missing parameters.");
        }

        return mapping;
    }

    DmisProgramData DMIS53Parser::parseDmisProgramFile(const std::string& filePath) {
        std::ifstream file(filePath);
        if (!file.is_open()) {
            DmisProgramData prog;
            prog.valid = false;
            prog.errorMessage = "Could not open DMIS file: " + filePath;
            return prog;
        }
        std::stringstream buffer;
        buffer << file.rdbuf();
        return parseDmisProgramText(buffer.str());
    }

    DmisProgramData DMIS53Parser::parseDmisProgramText(const std::string& sourceText) {
        DmisProgramData prog;
        std::istringstream stream(sourceText);
        std::string rawLine;
        std::string accumulatedLine;

        std::unordered_map<std::string, size_t> featureIndexByLabel;
        std::unordered_map<std::string, std::string> pendingRefIdByLabel;

        bool insideMeasBlock = false;
        size_t currentMeasFeatureIdx = 0;
        double unitScaleToMm = 1.0;

        auto getOrCreateFeature = [&](const std::string& rawLabel, const std::string& defaultType) -> DmisPlannedFeature& {
            std::string cleanLbl = toUpperStr(extractFeatureLabel(rawLabel));
            validateAndTrimIdentifier(cleanLbl);
            auto it = featureIndexByLabel.find(cleanLbl);
            if (it != featureIndexByLabel.end()) {
                return prog.features[it->second];
            }
            DmisPlannedFeature feat;
            feat.label = cleanLbl;
            feat.featureType = defaultType;
            if (pendingRefIdByLabel.count(cleanLbl)) {
                feat.refId = pendingRefIdByLabel[cleanLbl];
            }
            size_t newIdx = prog.features.size();
            prog.features.push_back(feat);
            featureIndexByLabel[cleanLbl] = newIdx;
            return prog.features.back();
        };

        auto processLogicalLine = [&](const std::string& logicalLine) {
            const std::string line = trimStr(logicalLine);
            if (line.empty()) return;

            std::string upperLine = toUpperStr(line);

            // 1. FILNAM/'PartName', 05.3
            if (upperLine.rfind("FILNAM/", 0) == 0) {
                auto args = splitCsvRespectingQuotes(line.substr(7));
                if (!args.empty()) {
                    prog.partName = unquoteStr(args[0]);
                }
                return;
            }

            // 2. UNITS/MM or UNITS/INCH
            if (upperLine.rfind("UNITS/", 0) == 0) {
                auto args = splitCsvRespectingQuotes(upperLine.substr(6));
                if (!args.empty()) {
                    const std::string unitTok = trimStr(args[0]);
                    if (unitTok == "IN" || unitTok == "INCH") {
                        prog.units = "INCH";
                        unitScaleToMm = 25.4;
                    }
                    else if (unitTok == "MM") {
                        prog.units = "MM";
                        unitScaleToMm = 1.0;
                    }
                }
                return;
            }

            // 3. SNSTYP/INDEX, 1, <diam>
            if (upperLine.rfind("SNSTYP/", 0) == 0) {
                auto args = splitCsvRespectingQuotes(line.substr(7));
                double diam = 0.0;
                if (args.size() >= 2 && tryParseDouble(args.back(), diam) && diam > 0.0) {
                    prog.stylusDiameterMm = diam * unitScaleToMm;
                }
                return;
            }

            // 4. CLEARP/ZPLUS, <z>
            if (upperLine.rfind("CLEARP/", 0) == 0) {
                auto args = splitCsvRespectingQuotes(line.substr(7));
                double zVal = 0.0;
                if (args.size() >= 2 && tryParseDouble(args[1], zVal)) {
                    prog.clearanceZMm = zVal * unitScaleToMm;
                }
                else if (args.size() == 1 && tryParseDouble(args[0], zVal)) {
                    prog.clearanceZMm = zVal * unitScaleToMm;
                }
                return;
            }

            // 5. REFID/F(FEAT_1), QIF, 'QPId', '<uuid>'
            if (upperLine.rfind("REFID/", 0) == 0) {
                try {
                    RefIdMapping refMap = parseRefIdStatement(line);
                    std::string cleanLbl = toUpperStr(extractFeatureLabel(refMap.targetObject));
                    pendingRefIdByLabel[cleanLbl] = refMap.valueOrObjId;
                    auto it = featureIndexByLabel.find(cleanLbl);
                    if (it != featureIndexByLabel.end()) {
                        prog.features[it->second].refId = refMap.valueOrObjId;
                    }
                }
                catch (...) {}
                return;
            }

            // 6. DATDEF/FA(DATUM_A), DAT(A)  or  DATDEF/F(DATUM_A), DAT(A)
            if (upperLine.rfind("DATDEF/", 0) == 0) {
                auto tokens = splitCsvRespectingQuotes(upperLine.substr(7));
                if (tokens.size() >= 2) {
                    std::string featLbl = extractFeatureLabel(tokens[0]);
                    std::string datLetter = extractParenLabel(tokens[1], "DAT");
                    if (!featLbl.empty() && !datLetter.empty()) {
                        prog.datumLetterToFeature[datLetter] = featLbl;
                        auto it = featureIndexByLabel.find(featLbl);
                        if (it != featureIndexByLabel.end()) {
                            prog.features[it->second].datumLetter = datLetter;
                        }
                    }
                }
                return;
            }

            // 7. DATSET/DAT(A), ZDIR, ZORIG, DAT(B), XDIR, YORIG, DAT(C), XORIG
            if (upperLine.rfind("DATSET/", 0) == 0 || upperLine.find("=DATSET/") != std::string::npos || upperLine.find("= DATSET/") != std::string::npos) {
                size_t dsPos = upperLine.find("DATSET/");
                auto tokens = splitCsvRespectingQuotes(upperLine.substr(dsPos + 7));
                std::vector<std::string> datLetters;
                for (const auto& tk : tokens) {
                    if (tk.rfind("DAT(", 0) == 0) {
                        std::string dl = extractParenLabel(tk, "DAT");
                        if (!dl.empty() && std::find(datLetters.begin(), datLetters.end(), dl) == datLetters.end()) {
                            datLetters.push_back(dl);
                        }
                    }
                }
                if (datLetters.size() >= 3) {
                    prog.datumAlignment.has321Alignment = true;
                    prog.datumAlignment.primaryDatumLetter = datLetters[0];
                    prog.datumAlignment.secondaryDatumLetter = datLetters[1];
                    prog.datumAlignment.tertiaryDatumLetter = datLetters[2];
                }
                return;
            }

            // 8. Feature Definition: F(LABEL) = FEAT/TYPE, ...
            if (upperLine.rfind("F(", 0) == 0 && upperLine.find("FEAT/") != std::string::npos) {
                size_t eqPos = line.find('=');
                size_t featPos = upperLine.find("FEAT/");
                if (eqPos != std::string::npos && featPos != std::string::npos && featPos > eqPos) {
                    std::string lhsLabel = line.substr(0, eqPos);
                    std::string rhsBody = line.substr(featPos + 5);
                    auto tokens = splitCsvRespectingQuotes(rhsBody);
                    if (!tokens.empty()) {
                        std::string fType = toUpperStr(tokens[0]);
                        DmisPlannedFeature& feat = getOrCreateFeature(lhsLabel, fType);
                        feat.featureType = fType;

                        std::vector<double> numericParams;
                        for (size_t i = 1; i < tokens.size(); ++i) {
                            double val = 0.0;
                            if (tryParseDouble(tokens[i], val)) {
                                numericParams.push_back(val);
                            }
                            else {
                                std::string sub = toUpperStr(tokens[i]);
                                if (sub == "INNER" || sub == "OUTER" || sub == "BORE" || sub == "BOSS" || sub == "UNBND" || sub == "BND") {
                                    feat.boundarySub = sub;
                                }
                            }
                        }

                        if (fType == "SPHERE") {
                            if (numericParams.size() >= 3) {
                                feat.nomX = numericParams[0] * unitScaleToMm;
                                feat.nomY = numericParams[1] * unitScaleToMm;
                                feat.nomZ = numericParams[2] * unitScaleToMm;
                            }
                            if (numericParams.size() >= 4) {
                                feat.nominalDiameter = numericParams[3] * unitScaleToMm;
                            }
                        }
                        else {
                            if (numericParams.size() >= 3) {
                                feat.nomX = numericParams[0] * unitScaleToMm;
                                feat.nomY = numericParams[1] * unitScaleToMm;
                                feat.nomZ = numericParams[2] * unitScaleToMm;
                            }
                            if (numericParams.size() >= 6) {
                                double nLen = std::hypot(numericParams[3], std::hypot(numericParams[4], numericParams[5]));
                                if (nLen > 1e-9) {
                                    feat.nomI = numericParams[3] / nLen;
                                    feat.nomJ = numericParams[4] / nLen;
                                    feat.nomK = numericParams[5] / nLen;
                                }
                            }
                            if (numericParams.size() >= 7 && (fType == "CIRCLE" || fType == "CYLNDR" || fType == "CYL")) {
                                feat.nominalDiameter = numericParams[6] * unitScaleToMm;
                            }
                        }
                    }
                }
                return;
            }

            // 9. MEAS/TYPE, F(LABEL), COUNT
            if (upperLine.rfind("MEAS/", 0) == 0) {
                auto tokens = splitCsvRespectingQuotes(line.substr(5));
                if (tokens.size() >= 2) {
                    std::string mType = toUpperStr(tokens[0]);
                    std::string fLbl = tokens[1];
                    DmisPlannedFeature& feat = getOrCreateFeature(fLbl, mType);
                    if (feat.featureType.empty()) {
                        feat.featureType = mType;
                    }
                    currentMeasFeatureIdx = featureIndexByLabel[toUpperStr(extractFeatureLabel(fLbl))];
                    insideMeasBlock = true;
                }
                return;
            }

            // 10. ENDMES
            if (upperLine.rfind("ENDMES", 0) == 0) {
                insideMeasBlock = false;
                return;
            }

            // 11. PTMEAS/CART, X, Y, Z, I, J, K
            if (insideMeasBlock && upperLine.rfind("PTMEAS/", 0) == 0 && currentMeasFeatureIdx < prog.features.size()) {
                auto tokens = splitCsvRespectingQuotes(line.substr(7));
                std::vector<double> nums;
                for (const auto& tk : tokens) {
                    double v = 0.0;
                    if (tryParseDouble(tk, v)) {
                        nums.push_back(v);
                    }
                }
                if (nums.size() >= 3) {
                    DmisTargetPoint pt;
                    pt.x = nums[0] * unitScaleToMm;
                    pt.y = nums[1] * unitScaleToMm;
                    pt.z = nums[2] * unitScaleToMm;
                    if (nums.size() >= 6) {
                        double len = std::hypot(nums[3], std::hypot(nums[4], nums[5]));
                        if (len > 1e-9) {
                            pt.i = nums[3] / len;
                            pt.j = nums[4] / len;
                            pt.k = nums[5] / len;
                        }
                    }
                    prog.features[currentMeasFeatureIdx].points.push_back(pt);
                }
                return;
            }
        };

        try {
            while (std::getline(stream, rawLine)) {
                std::string line = stripInlineComment(trimStr(rawLine));
                if (line.empty()) {
                    continue;
                }

                // ISO 22093 / DMIS 5.3 line continuation: trailing '$' (single) or '&'
                if (line.back() == '&' || line.back() == '$') {
                    accumulatedLine += trimStr(line.substr(0, line.size() - 1)) + " ";
                    continue;
                }
                if (!accumulatedLine.empty()) {
                    line = accumulatedLine + line;
                    accumulatedLine.clear();
                }

                processLogicalLine(line);
            }

            if (!accumulatedLine.empty()) {
                processLogicalLine(accumulatedLine);
                accumulatedLine.clear();
            }
        }
        catch (const std::exception& e) {
            prog.valid = false;
            prog.errorMessage = e.what();
            return prog;
        }

        // Resolve DATDEF feature labels into DmisPlannedFeature::datumLetter and DmisDatumSetRule
        for (const auto& kv : prog.datumLetterToFeature) {
            auto it = featureIndexByLabel.find(kv.second);
            if (it != featureIndexByLabel.end()) {
                prog.features[it->second].datumLetter = kv.first;
            }
        }
        if (prog.datumAlignment.has321Alignment) {
            auto itA = prog.datumLetterToFeature.find(prog.datumAlignment.primaryDatumLetter);
            auto itB = prog.datumLetterToFeature.find(prog.datumAlignment.secondaryDatumLetter);
            auto itC = prog.datumLetterToFeature.find(prog.datumAlignment.tertiaryDatumLetter);
            if (itA != prog.datumLetterToFeature.end() &&
                itB != prog.datumLetterToFeature.end() &&
                itC != prog.datumLetterToFeature.end()) {
                prog.datumAlignment.primaryFeatureLabel = itA->second;
                prog.datumAlignment.secondaryFeatureLabel = itB->second;
                prog.datumAlignment.tertiaryFeatureLabel = itC->second;
            }
            else {
                prog.datumAlignment.has321Alignment = false;
            }
        }
        else if (prog.datumLetterToFeature.count("A") && prog.datumLetterToFeature.count("B") && prog.datumLetterToFeature.count("C")) {
            prog.datumAlignment.has321Alignment = true;
            prog.datumAlignment.primaryDatumLetter = "A";
            prog.datumAlignment.secondaryDatumLetter = "B";
            prog.datumAlignment.tertiaryDatumLetter = "C";
            prog.datumAlignment.primaryFeatureLabel = prog.datumLetterToFeature["A"];
            prog.datumAlignment.secondaryFeatureLabel = prog.datumLetterToFeature["B"];
            prog.datumAlignment.tertiaryFeatureLabel = prog.datumLetterToFeature["C"];
        }

        prog.valid = !prog.features.empty();
        if (!prog.valid && prog.errorMessage.empty()) {
            prog.errorMessage = "No valid FEAT/ or MEAS/ blocks found in DMIS program.";
        }
        return prog;
    }
   
} // namespace OpenCMM
