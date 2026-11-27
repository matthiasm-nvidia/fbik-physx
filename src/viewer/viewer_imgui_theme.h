// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: LicenseRef-NvidiaProprietary
//
// NVIDIA CORPORATION, its affiliates and licensors retain all intellectual
// property and proprietary rights in and to this material, related
// documentation and any modifications thereto. Any use, reproduction,
// disclosure or distribution of this material and related documentation
// without an express license agreement from NVIDIA CORPORATION or
// its affiliates is strictly prohibited.

#pragma once

struct ImFont;
struct GLFWwindow;

namespace viewer::imgui_theme
{
void apply_kit_dark_style();
bool load_ui_font(GLFWwindow *window);
ImFont *ui_bold_font();
void init_ui_scale();
float ui_scale();
float ui(float value);

} // namespace viewer::imgui_theme
