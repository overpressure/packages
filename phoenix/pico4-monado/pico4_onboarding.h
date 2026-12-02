// Copyright 2026, overpressure contributors.
// SPDX-License-Identifier: BSL-1.0
/*
 * The setup panel's size (pico4-onboarding.cpp); its pages are in pico4_setup.h, its look in
 * pico4_ui.hpp, where each control registers its place as it is drawn.
 */
#pragma once

// A quarter larger than the type needs, at a quarter more metres: room for longer languages.
#define PICO4_TOUR_W 1250
#define PICO4_TOUR_H 750
#define PICO4_TOUR_M 1.5f

// The pages' texts, in every language, are in pico4-onboarding.strings; what to press to pair one
// controller is PICO OS's instruction (its station service listens meanwhile).
