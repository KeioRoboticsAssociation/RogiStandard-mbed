#pragma once
#include <mbed.h>

#include "Isection.hpp"

template <int N>
class SectionController {
public:
    SectionController(array<ISection*, N> sections)
        : sections_(sections),
          is_running_(false) {}

    void start() {
        if (sections_.empty() || is_running_) {
            return;
        }

        is_running_ = true;
        thread_.start(callback(this, &SectionController::run));
    }

    void stop() {
        is_running_ = false;
        thread_.join();
    }

    bool isRunning() { return is_running_; }

private:
    array<ISection*, N> sections_;
    Thread thread_;
    bool is_running_;

    void run() {
        for (ISection* section : sections_) {
            if (!is_running_) {
                break;
            }

            section->action();
        }

        // 全てのセクションが完了
        is_running_ = false;
    }
};
