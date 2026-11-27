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
#include <filesystem>
#include <string>
#include <vector>

namespace viewer
{
class RecentFiles
{
  public:
    explicit RecentFiles(std::filesystem::path storage);
    // Call only after successfully loading the USD stage. Updates most-recent-first order.
    void add(const std::string &path);
    void save() const;
    const std::vector<std::string> &paths() const { return paths_; }

  private:
    std::filesystem::path storage_;
    std::vector<std::string> paths_;
};
} // namespace viewer
