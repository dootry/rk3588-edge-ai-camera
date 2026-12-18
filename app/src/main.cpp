// SPDX-License-Identifier: MIT
#include <cstdio>
#include <string>

#include "config.h"
#include "pipeline.h"

int main(int argc, char** argv) {
    edgecam::Config cfg;
    std::string err;
    bool help = false;
    if (!edgecam::Config::parse(argc, argv, &cfg, &err, &help)) {
        std::fprintf(stderr, "参数错误: %s\n\n%s", err.c_str(), edgecam::Config::usage());
        return 2;
    }
    if (help) {
        std::printf("%s", edgecam::Config::usage());
        return 0;
    }

    edgecam::Pipeline pipeline(cfg);
    if (!pipeline.init(&err)) {
        std::fprintf(stderr, "初始化失败: %s\n", err.c_str());
        return 1;
    }
    return pipeline.run();
}
