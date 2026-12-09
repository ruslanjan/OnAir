// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Bluetooth LE advertising: the link-layer pieces of the advertising physical channel (Core spec vol 6 part B) and the advertising data
// structures (Core Specification Supplement part A), as scanner apps show them. Receive side only: a CONNECT_IND is shown as a
// connection request and never followed. Port of core/src/ble/ble_proto.cpp.

pub fn company_name(id: i32) -> Option<&'static str> {
    const T: &[(i32, &str)] = &[
        (0x0000, "Ericsson"),
        (0x0001, "Nokia"),
        (0x0002, "Intel"),
        (0x0003, "IBM"),
        (0x0004, "Toshiba"),
        (0x0006, "Microsoft"),
        (0x0008, "Motorola"),
        (0x000D, "Texas Instruments"),
        (0x000F, "Broadcom"),
        (0x001D, "Qualcomm"),
        (0x0030, "STMicroelectronics"),
        (0x004C, "Apple"),
        (0x0059, "Nordic Semiconductor"),
        (0x0075, "Samsung"),
        (0x0087, "Garmin"),
        (0x009E, "Bose"),
        (0x00C4, "LG Electronics"),
        (0x00E0, "Google"),
        (0x012D, "Sony"),
        (0x0171, "Amazon"),
        (0x027D, "Huawei"),
        (0x02E5, "Espressif"),
        (0x038F, "Xiaomi"),
        (0x0499, "Ruuvi Innovations"),
        (0xFFFF, "test / no company"),
    ];
    T.iter().find(|c| c.0 == id).map(|c| c.1)
}

pub fn uuid16_name(u: i32) -> Option<&'static str> {
    const T: &[(i32, &str)] = &[
        (0x1800, "Generic Access"),
        (0x1801, "Generic Attribute"),
        (0x1802, "Immediate Alert"),
        (0x1803, "Link Loss"),
        (0x1804, "Tx Power"),
        (0x1805, "Current Time"),
        (0x1808, "Glucose"),
        (0x1809, "Health Thermometer"),
        (0x180A, "Device Information"),
        (0x180D, "Heart Rate"),
        (0x180F, "Battery"),
        (0x1810, "Blood Pressure"),
        (0x1812, "Human Interface Device"),
        (0x1814, "Running Speed and Cadence"),
        (0x1816, "Cycling Speed and Cadence"),
        (0x1818, "Cycling Power"),
        (0x181A, "Environmental Sensing"),
        (0x181B, "Body Composition"),
        (0x181C, "User Data"),
        (0x181D, "Weight Scale"),
        (0x1826, "Fitness Machine"),
        (0xFD6F, "Exposure Notification"),
        (0xFE2C, "Google Fast Pair"),
        (0xFE95, "Xiaomi"),
        (0xFE9F, "Google"),
        (0xFEAA, "Eddystone"),
        (0xFEED, "Tile"),
    ];
    T.iter().find(|c| c.0 == u).map(|c| c.1)
}
