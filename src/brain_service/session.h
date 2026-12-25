/**
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 *
 * @file session.h
 * @brief 共用状态历史、指令边界、时间约束和参考发布
 */

#ifndef SESSION_H
#define SESSION_H

#include <functional>
#include <memory>

#include "source.h"

namespace brain_runtime {

class Session {
public:
    explicit Session(Setup setup);
    ~Session();
    int Run(const std::function<bool()> &keep_running);
    void Spin(int wait_ms);
    const Statistics &Stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace brain_runtime

#endif  // SESSION_H
