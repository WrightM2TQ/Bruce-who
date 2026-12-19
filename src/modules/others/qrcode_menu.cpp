#include "qrcode_menu.h"
#include "../lib/TFT_eSPI_QRcode/src/qrcode.h"
#include "../lib/TFT_eSPI_QRcode/src/qrencode.h"
#include "core/config.h"
#include "core/display.h"
#include "core/mykeyboard.h"
#include "core/settings.h"
#include "core/utils.h"
#include <cstdlib>
#include <cstring>

uint16_t crc_ccitt_update(uint16_t crc, uint8_t data) {
    crc = (uint8_t)(crc >> 8) | (crc << 8);
    crc ^= data;
    crc ^= (uint8_t)(crc & 0xff) >> 4;
    crc ^= crc << 12;
    crc ^= (crc & 0x00ff) << 5;
    return crc;
}

String calculate_crc(String input) {
    size_t len = input.length();
    uint8_t *data = (uint8_t *)input.c_str();
    uint16_t crc = 0xffff;

    for (size_t i = 0; i < len; i++) { crc = crc_ccitt_update(crc, data[i]); }

    String crc_str = String(crc, HEX);
    crc_str.toUpperCase();
    while (crc_str.length() < 4) crc_str = "0" + crc_str; // Pad with zeros if needed

    return crc_str;
}

#ifndef USE_DUMMY_TFT
static bool renderFastQrBlock(const String &text, int boxX, int boxY, int scale, int quietPx) {
    if (text.length() == 0 || scale < 1 || quietPx < 0) return false;
    // Version 7 ECC-L matrix (45x45, max 154 bytes); keep safe margin below strinbuf[270].
    String safeText = (text.length() > 150) ? text.substring(0, 150) : text;
    memset(strinbuf, 0, 270);
    safeText.toCharArray(reinterpret_cast<char *>(strinbuf), 152);

    qrframe = static_cast<unsigned char *>(malloc(600));
    if (!qrframe) return false;
    memset(qrframe, 0, 600);
    qrencode();

    const int qrPx = static_cast<int>(WD) * scale;
    const int boxSize = qrPx + quietPx * 2;
    if (boxSize <= 0 || boxSize > 512) {
        free(qrframe);
        qrframe = nullptr;
        return false;
    }
    const size_t pixelCount = static_cast<size_t>(boxSize) * static_cast<size_t>(boxSize);
    uint16_t *buf = static_cast<uint16_t *>(malloc(pixelCount * sizeof(uint16_t)));
    if (buf) {
        // TFT_WHITE (0xFFFF) and TFT_BLACK (0x0000) are byte-order invariant across swapBytes modes.
        memset(buf, 0xFF, pixelCount * sizeof(uint16_t));
        for (int my = 0; my < static_cast<int>(WD); ++my) {
            for (int mx = 0; mx < static_cast<int>(WD); ++mx) {
                if (!QRBIT(mx, my)) continue;
                const int px0 = quietPx + mx * scale;
                const int py0 = quietPx + my * scale;
                for (int sy = 0; sy < scale; ++sy) {
                    uint16_t *rowPtr = buf + static_cast<size_t>(py0 + sy) * static_cast<size_t>(boxSize) + px0;
                    for (int sx = 0; sx < scale; ++sx) rowPtr[sx] = TFT_BLACK;
                }
            }
        }
        tft.pushImage(boxX, boxY, boxSize, boxSize, static_cast<const uint16_t *>(buf));
        free(buf);
    } else {
        // Low-RAM fallback: single white box + horizontal run-length black fillRects (zero white redraw).
        tft.fillRect(boxX, boxY, boxSize, boxSize, TFT_WHITE);
        for (int my = 0; my < static_cast<int>(WD); ++my) {
            int mx = 0;
            while (mx < static_cast<int>(WD)) {
                while (mx < static_cast<int>(WD) && !QRBIT(mx, my)) ++mx;
                const int runStart = mx;
                while (mx < static_cast<int>(WD) && QRBIT(mx, my)) ++mx;
                if (mx > runStart) {
                    tft.fillRect(
                        boxX + quietPx + runStart * scale,
                        boxY + quietPx + my * scale,
                        (mx - runStart) * scale,
                        scale,
                        TFT_BLACK
                    );
                }
            }
        }
    }

    free(qrframe);
    qrframe = nullptr;
    return true;
}

static int drawWrappedSmallText(
    const String &text,
    int x,
    int y,
    int maxChars,
    int maxLines,
    uint16_t color,
    int lineHeight
) {
    if (text.length() == 0 || maxChars < 1 || maxLines < 1) return y;
    tft.setTextSize(1);
    tft.setTextColor(color, bruceConfig.bgColor);
    int pos = 0;
    const int len = static_cast<int>(text.length());
    int lines = 0;
    while (pos < len && lines < maxLines) {
        int take = len - pos;
        if (take > maxChars) {
            int split = -1;
            for (int k = maxChars; k > maxChars / 2; --k) {
                char c = text[pos + k - 1];
                if (c == ' ' || c == '/' || c == '-') {
                    split = (c == ' ') ? (k - 1) : k;
                    break;
                }
            }
            take = (split > 0) ? split : maxChars;
        }
        String line = text.substring(pos, pos + take);
        line.trim();
        if (line.length() > 0) {
            tft.drawString(line, x, y, 1);
            y += lineHeight;
            ++lines;
        }
        pos += take;
        while (pos < len && text[pos] == ' ') ++pos;
    }
    return y;
}
#endif

void qrcode_display(const String &qrcodeUrl) {
#ifndef USE_DUMMY_TFT
    if (qrcodeUrl.length() == 0) {
        tft.fillScreen(bruceConfig.bgColor);
        return;
    }
    const int sw = tft.width();
    const int sh = tft.height();
    const int minSide = (sw < sh) ? sw : sh;
    int scale = (minSide - 12) / static_cast<int>(WD);
    if (scale < 1) scale = 1;
    const int qrPx = static_cast<int>(WD) * scale;
    int quietPx = ((minSide - qrPx) >= 16) ? 8 : ((minSide - qrPx) / 2);
    if (quietPx < 0) quietPx = 0;
    const int boxSize = qrPx + quietPx * 2;
    const int boxX = (sw - boxSize) / 2;
    const int boxY = (sh - boxSize) / 2;

    if (boxY > 0) tft.fillRect(0, 0, sw, boxY, TFT_WHITE);
    if (boxY + boxSize < sh) tft.fillRect(0, boxY + boxSize, sw, sh - (boxY + boxSize), TFT_WHITE);
    if (boxX > 0) tft.fillRect(0, boxY, boxX, boxSize, TFT_WHITE);
    if (boxX + boxSize < sw) tft.fillRect(boxX + boxSize, boxY, sw - (boxX + boxSize), boxSize, TFT_WHITE);
    renderFastQrBlock(qrcodeUrl, boxX, boxY, scale, quietPx);
    tft.display();

    delay(250); // Avoid carrying over the Sel press that opened the QR screen
    while (!check(EscPress) && !check(SelPress)) delay(20);
    tft.fillScreen(bruceConfig.bgColor);
#else
    (void)qrcodeUrl;
#endif
}

void qrcode_display_card(
    const String &qrcodeUrl,
    const String &title,
    const String &moduleName,
    const String &hint
) {
#ifndef USE_DUMMY_TFT
    const uint32_t t0 = micros();
    const int sw = tft.width();
    const int sh = tft.height();

    String shortUrl = qrcodeUrl;
    if (shortUrl.startsWith("https://")) shortUrl = shortUrl.substring(8);
    else if (shortUrl.startsWith("http://")) shortUrl = shortUrl.substring(7);

    const bool landscapeCard = (sw >= sh && sw >= 180 && sh >= 110);
    if (landscapeCard) {
        const int maxBoxByH = sh - 12;
        const int maxBoxByW = (sw * 46) / 100;
        const int maxBox = (maxBoxByH < maxBoxByW) ? maxBoxByH : maxBoxByW;
        int scale = (maxBox - 12) / static_cast<int>(WD);
        if (scale < 1) scale = 1;
        const int qrPx = static_cast<int>(WD) * scale;
        int quietPx = (maxBox - qrPx) / 2;
        if (quietPx > 8) quietPx = 8;
        if (quietPx < 4) quietPx = 4;
        if (qrPx + quietPx * 2 > sh - 4) {
            quietPx = (sh - 4 - qrPx) / 2;
            if (quietPx < 0) quietPx = 0;
        }
        const int boxSize = qrPx + quietPx * 2;
        const int boxX = 6;
        const int boxY = (sh - boxSize) / 2;

        // Clear only non-overlapping background bands to avoid redundant SPI pixels under QR block.
        if (boxY > 0) tft.fillRect(0, 0, sw, boxY, bruceConfig.bgColor);
        if (boxY + boxSize < sh) {
            tft.fillRect(0, boxY + boxSize, sw, sh - (boxY + boxSize), bruceConfig.bgColor);
        }
        if (boxX > 0) tft.fillRect(0, boxY, boxX, boxSize, bruceConfig.bgColor);
        const int rightStart = boxX + boxSize;
        if (rightStart < sw) tft.fillRect(rightStart, boxY, sw - rightStart, boxSize, bruceConfig.bgColor);

        const uint32_t tQr0 = micros();
        renderFastQrBlock(qrcodeUrl, boxX, boxY, scale, quietPx);
        const uint32_t qrUs = micros() - tQr0;

        const int textX = rightStart + 8;
        const int textW = sw - textX - 4;
        const int maxChars = (textW / 6 > 1) ? (textW / 6) : 1;
        const int footerY = sh - 12;

        int y = (boxY > 6) ? boxY : 6;
        y = drawWrappedSmallText(title, textX, y, maxChars, 2, TFT_RED, 10);
        if (y + 4 < footerY) {
            tft.drawFastHLine(textX, y + 1, textW, TFT_DARKGREY);
            y += 6;
        }
        if (y + 10 <= footerY) {
            const int modLines = (footerY - y >= 48) ? 2 : 1;
            y = drawWrappedSmallText(moduleName, textX, y, maxChars, modLines, TFT_WHITE, 10);
            y += 3;
        }
        if (y + 10 <= footerY) {
            const int hintLines = (footerY - y >= 34) ? 2 : 1;
            y = drawWrappedSmallText(hint, textX, y, maxChars, hintLines, TFT_YELLOW, 10);
            y += 3;
        }
        if (y + 10 <= footerY) {
            const int urlLines = (footerY - y >= 20) ? 2 : 1;
            drawWrappedSmallText(shortUrl, textX, y, maxChars, urlLines, bruceConfig.priColor, 10);
        }

        tft.setTextSize(1);
        tft.setTextColor(TFT_LIGHTGREY, bruceConfig.bgColor);
        tft.drawString("[OK/ESC] Back", textX, footerY, 1);
        tft.display();

        const uint32_t totalUs = micros() - t0;
        Serial.printf(
            "[QR_CARD] qr=%luus total=%luus box=%dx%d url=%s\n",
            (unsigned long)qrUs,
            (unsigned long)totalUs,
            boxSize,
            boxSize,
            shortUrl.c_str()
        );
    } else {
        // Portrait or compact screen fallback: bound QR size by BOTH width and height
        tft.fillScreen(bruceConfig.bgColor);
        const int maxBoxByW = sw - 8;
        const int maxBoxByH = (sh >= 100) ? ((sh * 56) / 100) : (sh - 16);
        int maxBox = (maxBoxByW < maxBoxByH) ? maxBoxByW : maxBoxByH;
        if (maxBox < static_cast<int>(WD)) maxBox = static_cast<int>(WD);
        int scale = (maxBox - 4) / static_cast<int>(WD);
        if (scale < 1) scale = 1;
        const int qrPx = static_cast<int>(WD) * scale;
        int quietPx = (maxBox - qrPx) / 2;
        if (quietPx > 6) quietPx = 6;
        if (quietPx < 0) quietPx = 0;
        const int boxSize = qrPx + quietPx * 2;
        const int boxX = (sw - boxSize) / 2;
        const int boxY = (boxSize + 20 <= sh) ? 4 : ((sh - boxSize) / 2);

        const uint32_t tQr0 = micros();
        renderFastQrBlock(qrcodeUrl, boxX, boxY, scale, quietPx);
        const uint32_t qrUs = micros() - tQr0;

        const int footerY = sh - 10;
        const int maxChars = ((sw - 8) / 6 > 1) ? ((sw - 8) / 6) : 1;
        int y = boxY + boxSize + 4;
        if (y + 10 <= footerY) y = drawWrappedSmallText(title, 4, y, maxChars, 1, TFT_RED, 10);
        if (y + 10 <= footerY) y = drawWrappedSmallText(moduleName, 4, y, maxChars, 1, TFT_WHITE, 10);
        if (y + 10 <= footerY) y = drawWrappedSmallText(hint, 4, y, maxChars, 1, TFT_YELLOW, 10);
        if (y + 10 <= footerY) drawWrappedSmallText(shortUrl, 4, y, maxChars, 2, bruceConfig.priColor, 10);
        if (boxY + boxSize <= footerY) {
            tft.setTextSize(1);
            tft.setTextColor(TFT_LIGHTGREY, bruceConfig.bgColor);
            tft.drawString("[OK/ESC] Back", 4, footerY, 1);
        }
        tft.display();

        const uint32_t totalUs = micros() - t0;
        Serial.printf(
            "[QR_CARD] qr=%luus total=%luus box=%dx%d url=%s\n",
            (unsigned long)qrUs,
            (unsigned long)totalUs,
            boxSize,
            boxSize,
            shortUrl.c_str()
        );
    }

    delay(250);
    while (!check(EscPress) && !check(SelPress)) delay(20);
    tft.fillScreen(bruceConfig.bgColor);
#else
    (void)qrcodeUrl;
    (void)title;
    (void)moduleName;
    (void)hint;
#endif
}

void display_custom_qrcode() {
    String message = keyboard("", 100, "QRCode text:");
    return qrcode_display(message);
}

void pix_qrcode() {
    String key = keyboard("", 25, "PIX Key:");
    if (key == "\x1B") return;
    String key_length = key.length() >= 10 ? String(key.length()) : "0" + String(key.length());
    String amount = num_keyboard("1000.00", 10, "Int amount:");
    if (amount == "\x1B") return;
    amount = String(amount.toFloat());
    String amount_length = amount.length() >= 10 ? String(amount.length()) : "0" + String(amount.length());

    String data0 = "0014BR.GOV.BCB.PIX01" + key_length + key;

    String pix_code = "00020126" + String(data0.length()) + data0 + "52040000530398654" + amount_length +
                      amount + "5802BR5909Bruce PIX6014Rio de Janeiro62070503***6304";
    String crc = calculate_crc(pix_code);

    return qrcode_display(pix_code + crc);
}

void qrcode_menu() {

    std::vector<Option> options;

    // Add QR codes from the config
    for (const auto &entry : bruceConfig.qrCodes) {
        options.push_back({entry.menuName.c_str(), lambdaHelper(qrcode_display, entry.content)});
    }

    options.push_back({"PIX", pix_qrcode});
    options.push_back({"Custom", custom_qrcode_menu});
    addOptionToMainMenu();

    loopOptions(options);
    options.clear();
}

void custom_qrcode_menu() {
    options = {
        {"Display",      display_custom_qrcode  },
        {"Save&Display", save_and_display_qrcode},
        {"Remove",       remove_custom_qrcode   },
        {"Back",         qrcode_menu            }
    };
    loopOptions(options);
}

void save_and_display_qrcode() {

    String name = keyboard("", 100, "QRCode name:");
    if (name == "\x1B") return;
    if (name.isEmpty()) {
        displayError("Name cannot be empty!");
        delay(1000);
        return;
    }

    if (std::any_of(
            bruceConfig.qrCodes.begin(),
            bruceConfig.qrCodes.end(),
            [&](const BruceConfig::QrCodeEntry &entry) { return entry.menuName == name; }
        )) {
        displayError("Name already exists!");
        delay(1000);
        return;
    }

    String text = keyboard("", 100, "QRCode text:");
    if (text == "\x1B") return;

    bruceConfig.addQrCodeEntry(name, text);
    return qrcode_display(text);
}

void remove_custom_qrcode() {
    if (bruceConfig.qrCodes.empty()) {
        displayInfo("There is nothing to remove!");
        delay(1000);
        custom_qrcode_menu();
    }
    std::vector<Option> options;

    // Populate options with the QR codes from the config
    for (const auto &entry : bruceConfig.qrCodes) {
        options.emplace_back(entry.menuName.c_str(), [=]() {
            bruceConfig.removeQrCodeEntry(entry.menuName);
            log_i("Removed QR code: %s", entry.menuName.c_str());
            custom_qrcode_menu();
        });
    }

    options.emplace_back("Back", [=]() { custom_qrcode_menu(); });

    loopOptions(options);
}
