#ifndef IONOSPP_TOOLBOX_POST_PLOT_H
#define IONOSPP_TOOLBOX_POST_PLOT_H

// View the scientific output in a browser or import the vector figure in a paper.
static void write_post_plot(FILE *output, SppResult **rows, int epochs, int models,
                            const ReferenceInput &reference)
{
    using ionospp::post::Errors;
    const bool relative = reference.samples.empty();
    std::vector<std::vector<Errors>> values(models);
    const Errors gap{NAN,NAN,NAN,NAN,NAN};
    const char *colors[] = {"#1944a0","#7a4ab3","#09775c","#ca4939","#9e6708",
                            "#be3e80","#268287","#6d793a","#515868","#3b8bef"};
    ionospp::post::Reference local{};
    bool local_ready = false;
    int first = 0;
    while (!rows[first]) ++first;
    const auto &start = rows[first][0];
    std::vector<double> elapsed(epochs);
    for (int epoch = 0; epoch < epochs; ++epoch) {
        const auto &row = rows[first][epoch];
        elapsed[epoch] = (row.gps_week - start.gps_week)*604800.0 + row.gps_tow - start.gps_tow;
    }
    const auto extrema = std::minmax_element(elapsed.begin(),elapsed.end());
    const double t0 = *extrema.first, duration = std::max(1.0,*extrema.second-t0);
    for (int model = 0; model < models; ++model) {
        if (!rows[model]) continue;
        values[model].assign(epochs,gap);
        for (int epoch = 0; epoch < epochs; ++epoch) {
            const auto &row = rows[model][epoch];
            if (!post_success(row)) continue;
            if (relative && !local_ready) {
                local = ReferenceInput::from_xyz(row.x,row.y,row.z,0);
                local_ready = true;
            }
            const auto origin = relative ? &local : reference.match(row.gps_week,row.gps_tow);
            if (origin) values[model][epoch] = ionospp::post::position_errors(row.x,row.y,row.z,*origin);
        }
    }
    fputs("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1060\" height=\"1020\" viewBox=\"0 0 1060 1020\">\n"
          "<rect width=\"100%\" height=\"100%\" fill=\"white\"/>\n"
          "<g font-family=\"sans-serif\" fill=\"#17243a\">\n",output);
    fprintf(output,"<text x=\"75\" y=\"30\" font-size=\"22\">%s</text>\n",
        relative ? "SPP displacement from first successful solution" : "SPP error relative to supplied reference");
    int legend_index = 0;
    for (int model = 0; model < models; ++model) {
        if (values[model].empty()) continue;
        fprintf(output,"<text x=\"%d\" y=\"58\" font-size=\"14\" fill=\"%s\">%s</text>\n",
            75 + legend_index++ * 97,colors[model % std::size(colors)],rows[model][0].model_name);
    }
    const char *labels[] = {"East", "North", "Up", "Horizontal", "3D"};
    for (size_t axis = 0; axis < std::size(labels); ++axis) {
        double low = 0, high = 0;
        bool has_data = false;
        for (const auto &series : values) for (const auto &row : series) {
            if (!std::isfinite(row[axis])) continue;
            has_data = true;
            low = std::min(low,row[axis]);
            high = std::max(high,row[axis]);
        }
        const int top = 90 + static_cast<int>(axis)*175;
        if (high == low) high += 1.0;
        fprintf(output,"<text x=\"75\" y=\"%d\" font-size=\"15\">%s (m)</text>\n",top-7,labels[axis]);
        for (int tick = 0; tick <= 4; ++tick) {
            const int y = top + 35*tick;
            fprintf(output,"<path d=\"M75 %d H1015\" stroke=\"#dce3ea\"/>"
                "<text x=\"69\" y=\"%d\" text-anchor=\"end\" font-size=\"11\">%.4g</text>\n",
                y,y+4,high-(high-low)*tick/4);
        }
        if (!has_data) fprintf(output,"<text x=\"92\" y=\"%d\" font-size=\"13\">No matched solutions</text>\n",top+65);
        for (int model = 0; model < models; ++model) {
            if (values[model].empty()) continue;
            fprintf(output,"<path fill=\"none\" stroke=\"%s\" stroke-width=\"1.1\" d=\"",colors[model % std::size(colors)]);
            bool previous = false;
            for (int epoch = 0; epoch < epochs; ++epoch) {
                const double value = values[model][epoch][axis];
                if (!std::isfinite(value)) { previous = false; continue; }
                const double x = 75 + 940 * (elapsed[epoch]-t0)/duration;
                const double y = top + 140 * (high-value)/(high-low);
                if (!previous) fprintf(output,"M%.2f %.2fh0.1",x,y);
                else fprintf(output,"L%.2f %.2f",x,y);
                previous = true;
            }
            fputs("\"/>\n",output);
        }
    }
    for (int tick = 0; tick <= 4; ++tick)
        fprintf(output,"<text x=\"%d\" y=\"952\" text-anchor=\"middle\" font-size=\"11\">%.2f</text>\n",
            75+235*tick,t0+duration*tick/4);
    fputs("<text x=\"545\" y=\"985\" text-anchor=\"middle\" font-size=\"14\">GPS seconds since first input epoch</text>"
          "</g></svg>\n",output);
}
#endif
