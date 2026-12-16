#ifndef IONOSPP_TOOLBOX_POST_STATISTICS_H
#define IONOSPP_TOOLBOX_POST_STATISTICS_H

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "ionospp_post_statistics.h"

static bool post_success(const SppResult &row)
{
    return row.status > 0 && row.failure_code == SPP_FAILURE_NONE && !row.error_msg[0] &&
           std::isfinite(row.x) && std::isfinite(row.y) && std::isfinite(row.z);
}

static std::vector<bool> common_post_epochs(SppResult **rows, int epochs, int models)
{
    std::vector<bool> common(epochs, true);
    for (int model = 0; model < models; ++model) {
        if (!rows[model]) continue;
        for (int epoch = 0; epoch < epochs; ++epoch)
            common[epoch] = common[epoch] && post_success(rows[model][epoch]);
    }
    return common;
}

static void write_common_epochs(FILE *output, SppResult **rows, int epochs,
                                const std::vector<bool> &common)
{
    int first = 0;
    while (!rows[first]) ++first;
    fputs("epoch_index,gps_week,gps_tow,common_success\n", output);
    for (int epoch = 0; epoch < epochs; ++epoch) {
        const auto &row = rows[first][epoch];
        fprintf(output, "%d,%d,%.9f,%d\n", epoch, row.gps_week, row.gps_tow,
                common[epoch] ? 1 : 0);
    }
}

static void write_post_statistics(FILE *output, SppResult **rows, int epochs, int models,
                                  const std::vector<bool> &common,
                                  const ReferenceInput &reference)
{
    using namespace ionospp::post;
    const auto common_count = std::count(common.begin(), common.end(), true);
    fputs("model_index,model_name,scope,input_epochs,attempted_epochs,successful_epochs,common_epochs,"
          "availability,common_coverage,"
          "ref_x_m,ref_y_m,ref_z_m", output);
    for (const char *component : {"east", "north", "up", "horizontal", "error_3d"}) {
        fprintf(output, ",%s_count", component);
        for (const char *stat : {"mean", "std", "rmse", "median", "p68_abs", "p95_abs", "max_abs"})
            fprintf(output, ",%s_%s_m", component, stat);
    }
    fputc('\n', output);
    for (int model = 0; model < models; ++model) {
        if (!rows[model]) continue;
        int attempted = 0, successful = 0;
        ErrorSeries operational, joint;
        for (int epoch = 0; epoch < epochs; ++epoch) {
            const auto &row = rows[model][epoch];
            attempted += row.attempted != 0;
            if (!post_success(row)) continue;
            ++successful;
            const auto origin = reference.match(row.gps_week,row.gps_tow);
            if (!origin) continue;
            const auto errors = position_errors(row.x, row.y, row.z, *origin);
            for (size_t i = 0; i < errors.size(); ++i) {
                operational[i].push_back(errors[i]);
                if (common[epoch]) joint[i].push_back(errors[i]);
            }
        }
        for (bool joint_scope : {false, true}) {
            fprintf(output, "%d,", model);
            quoted(output, rows[model][0].model_name);
            fprintf(output, ",%s,%d,%d,%d,%td,%.9f,%.9f",
                    joint_scope ? "common" : "operational", epochs, attempted, successful,
                    common_count, static_cast<double>(successful) / epochs,
                    static_cast<double>(common_count) / epochs);
            const auto origin = reference.timed ? nullptr : reference.match(0,0);
            if (origin)
                fprintf(output, ",%.12g,%.12g,%.12g", (*origin)[0], (*origin)[1], (*origin)[2]);
            else fputs(",,,", output);
            for (const auto &values : joint_scope ? joint : operational) {
                std::vector<double> stats;
                append_stats(stats, values);
                for (double value : stats) {
                    fputc(',', output);
                    if (std::isfinite(value)) fprintf(output, "%.9f", value);
                }
            }
            fputc('\n', output);
        }
    }
}

static void write_post_errors(FILE *output, SppResult **rows, int epochs, int models,
                              const std::vector<bool> &common, const ReferenceInput &reference)
{
    fputs("epoch_index,model_index,model_name,gps_week,gps_tow,successful,common_success,"
          "reference_matched,east_m,north_m,up_m,horizontal_m,error_3d_m\n",output);
    for (int model = 0; model < models; ++model) {
        if (!rows[model]) continue;
        for (int epoch = 0; epoch < epochs; ++epoch) {
            const auto &row = rows[model][epoch];
            const bool success = post_success(row);
            const auto origin = reference.match(row.gps_week,row.gps_tow);
            fprintf(output,"%d,%d,",epoch,model);
            quoted(output,row.model_name);
            fprintf(output,",%d,%.9f,%d,%d,%d",row.gps_week,row.gps_tow,success,
                common[epoch] ? 1 : 0,origin != nullptr);
            if (success && origin) {
                for (double value : ionospp::post::position_errors(row.x,row.y,row.z,*origin))
                    fprintf(output,",%.9f",value);
            } else fputs(",,,,,",output);
            fputc('\n',output);
        }
    }
}

#endif
