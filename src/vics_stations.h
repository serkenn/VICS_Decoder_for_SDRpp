#pragma once
#include <cstdint>

// ---------------------------------------------------------------------------
// VICS FM 多重放送を送出する NHK-FM 親局 (都道府県庁所在地) 周波数テーブル。
//
// VICS の FM 多重放送は全国の NHK-FM で送出される。ここでは 47 都道府県の
// 親局周波数を収録する (公開されている放送周波数)。周波数は事実情報であり、
// 検証には Panasonic Strada 地図カード内の AMFMVICS.DAT (FM-VICS 局テーブル、
// 532 局・100 kHz 単位) を用いた。
//
// 中継局を含む詳細な周波数は受信地により異なるため、実際に受信できない場合は
// 最寄りの NHK-FM 中継局周波数に手動同調すること。
// ---------------------------------------------------------------------------

namespace vics {

    struct Station {
        const char* pref;   // 都道府県 (親局所在地)
        double freqHz;      // NHK-FM 親局周波数
    };

    // 表示名は SDR++ 既定フォント (CJK 非対応) でも表示できるよう ASCII (ローマ字)。
    static const Station STATIONS[] = {
        { "Hokkaido (Sapporo)",   85200000.0 },
        { "Aomori",               86000000.0 },
        { "Iwate (Morioka)",      83100000.0 },
        { "Miyagi (Sendai)",      82500000.0 },
        { "Akita",                86700000.0 },
        { "Yamagata",             82100000.0 },
        { "Fukushima",            85300000.0 },
        { "Ibaraki (Mito)",       83200000.0 },
        { "Tochigi (Utsunomiya)", 80300000.0 },
        { "Gunma (Maebashi)",     81600000.0 },
        { "Saitama",              85100000.0 },
        { "Chiba",                80700000.0 },
        { "Tokyo",                82500000.0 },
        { "Kanagawa (Yokohama)",  81900000.0 },
        { "Niigata",              82300000.0 },
        { "Toyama",               81500000.0 },
        { "Ishikawa (Kanazawa)",  82200000.0 },
        { "Fukui",                83400000.0 },
        { "Yamanashi (Kofu)",     85600000.0 },
        { "Nagano",               84000000.0 },
        { "Gifu",                 83600000.0 },
        { "Shizuoka",             88800000.0 },
        { "Aichi (Nagoya)",       82500000.0 },
        { "Mie (Tsu)",            81800000.0 },
        { "Shiga (Otsu)",         84000000.0 },
        { "Kyoto",                82800000.0 },
        { "Osaka",                88100000.0 },
        { "Hyogo (Kobe)",         86500000.0 },
        { "Nara",                 87400000.0 },
        { "Wakayama",             84700000.0 },
        { "Tottori",              85800000.0 },
        { "Shimane (Matsue)",     84500000.0 },
        { "Okayama",              88700000.0 },
        { "Hiroshima",            88300000.0 },
        { "Yamaguchi",            85300000.0 },
        { "Tokushima",            83400000.0 },
        { "Kagawa (Takamatsu)",   86000000.0 },
        { "Ehime (Matsuyama)",    87700000.0 },
        { "Kochi",                87500000.0 },
        { "Fukuoka",              84800000.0 },
        { "Saga",                 81600000.0 },
        { "Nagasaki",             84500000.0 },
        { "Kumamoto",             85400000.0 },
        { "Oita",                 88900000.0 },
        { "Miyazaki",             86200000.0 },
        { "Kagoshima",            85600000.0 },
        { "Okinawa (Naha)",       88100000.0 },
    };

    static constexpr int STATION_COUNT = sizeof(STATIONS) / sizeof(STATIONS[0]);

} // namespace vics
