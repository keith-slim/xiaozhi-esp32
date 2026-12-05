#pragma once
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace speech_text {
enum class Result { Ok, InvalidUtf8, TooLong };

// Live audio text preparation shared with S3-stackchan (c268b559).
namespace detail {
constexpr bool decode(std::string_view text, size_t offset, uint32_t &cp, size_t &bytes)
{
    if (offset >= text.size()) return false;
    const uint8_t first = static_cast<uint8_t>(text[offset]);
    if (first < 0x80) { cp = first; bytes = 1; return first != 0; }
    bytes = first >= 0xc2 && first <= 0xdf ? 2 : first >= 0xe0 && first <= 0xef ? 3 :
            first >= 0xf0 && first <= 0xf4 ? 4 : 0;
    if (!bytes || bytes > text.size() - offset) return false;
    cp = first & (bytes == 2 ? 0x1f : bytes == 3 ? 0x0f : 0x07);
    for (size_t i = 1; i < bytes; ++i) {
        const uint8_t value = static_cast<uint8_t>(text[offset + i]);
        if ((value & 0xc0) != 0x80) return false;
        cp = (cp << 6) | (value & 0x3f);
    }
    return cp >= (bytes == 2 ? 0x80U : bytes == 3 ? 0x800U : 0x10000U) &&
           cp <= 0x10ffff && !(cp >= 0xd800 && cp <= 0xdfff);
}

// 星・音符・ハート・絵文字など、吹き出しの見た目だけに使う文字。
// 句読点、長音、割合、温度、四則演算など意味や抑揚に必要な記号は含めない。
constexpr bool display_only_symbol(uint32_t cp)
{
    const bool wrapper = cp == '"' || cp == '\'' || cp == '(' || cp == ')' || cp == '[' ||
                         cp == ']' || cp == '{' || cp == '}' || cp == '<' || cp == '>' ||
                         (cp >= 0x2018 && cp <= 0x201f) || (cp >= 0x3008 && cp <= 0x3011) ||
                         (cp >= 0x3014 && cp <= 0x301b) || cp == 0xff08 || cp == 0xff09 ||
                         cp == 0xff3b || cp == 0xff3d || cp == 0xff5b || cp == 0xff5d ||
                         cp == 0xff62 || cp == 0xff63;
    return wrapper || cp == 0x00a9 || cp == 0x00ae || cp == 0x200d || cp == 0x203b ||
           cp == 0x20e3 || cp == 0x2122 || cp == 0x2139 || cp == 0x3030 ||
           cp == 0x303d || (cp >= 0x2190 && cp <= 0x21ff) ||
           (cp >= 0x2300 && cp <= 0x27bf) || (cp >= 0x2900 && cp <= 0x29ff) ||
           (cp >= 0x2b00 && cp <= 0x2bff) || (cp >= 0x3200 && cp <= 0x32ff) ||
           (cp >= 0xfe00 && cp <= 0xfe0f) || (cp >= 0x1f000 && cp <= 0x1faff) ||
           (cp >= 0x1fc00 && cp <= 0x1ffff) || (cp >= 0xe0020 && cp <= 0xe007f) ||
           (cp >= 0xe0100 && cp <= 0xe01ef);
}
}

// 吹き出し用の原文は変更せず、Gemini Liveへ渡す音声用コピーから装飾記号だけを除く。
constexpr Result ForLiveAudio(std::string_view source, char *output, size_t capacity, size_t &written)
{
    written = 0;
    if (!output || !capacity) return Result::TooLong;
    output[0] = '\0';
    for (size_t offset = 0; offset < source.size();) {
        uint32_t cp = 0;
        size_t bytes = 0;
        if (!detail::decode(source, offset, cp, bytes)) {
            output[0] = '\0'; written = 0; return Result::InvalidUtf8;
        }
        if (!detail::display_only_symbol(cp)) {
            if (bytes >= capacity - written) {
                output[0] = '\0'; written = 0; return Result::TooLong;
            }
            for (size_t i = 0; i < bytes; ++i) output[written++] = source[offset + i];
        }
        offset += bytes;
    }
    output[written] = '\0';
    return Result::Ok;
}

} // namespace speech_text
