#ifndef IONOSPP_TOOLBOX_REFERENCE_INPUT_H
#define IONOSPP_TOOLBOX_REFERENCE_INPUT_H

#include <fstream>
#include <sstream>
#include <tuple>

#include "text_input.h"

struct ReferenceSample {
    int week = 0;
    double tow = 0;
    ionospp::post::Reference origin{};
};

struct ReferenceInput {
    std::vector<ReferenceSample> samples;
    bool timed = false;
    double tolerance = 0.25;

    static ionospp::post::Reference from_xyz(double x, double y, double z, double up)
    {
        const double norm = std::hypot(x,y,z);
        if (!std::isfinite(norm) || norm < 5e6 || norm > 8e6)
            throw std::runtime_error("invalid terrestrial ECEF coordinates");
        const double xyz[] = {x,y,z};
        double enu[] = {0,0,up}, llh[3], delta[3];
        ecef2pos(xyz,llh);
        enu2ecef(llh,enu,delta);
        return {x + delta[0], y + delta[1], z + delta[2],
            llh[0] / ionospp::post::radians, llh[1] / ionospp::post::radians};
    }

    void read_csv(std::istream &input, const std::string &header, double up)
    {
        auto fields = comma_fields(header);
        const auto column = [&](const char *first, const char *second = "") {
            for (size_t i = 0; i < fields.size(); ++i)
                if (trim(fields[i]) == first || (second[0] && trim(fields[i]) == second)) return i;
            return fields.size();
        };
        const auto week = column("gps_week"), tow = column("gps_tow_s","gps_tow");
        const auto x = column("x_m","ECEF_X_m"), y = column("y_m","ECEF_Y_m"), z = column("z_m","ECEF_Z_m");
        timed = week < fields.size() && tow < fields.size();
        if ((week < fields.size()) != (tow < fields.size()) || std::max({x,y,z}) >= fields.size())
            throw std::runtime_error("reference CSV requires ECEF X,Y,Z and, for a track, both GPS week and TOW");
        const auto quality = column("quality","Q");
        std::string line;
        while (std::getline(input,line)) {
            if (trim(line).empty()) continue;
            auto values = comma_fields(line);
            if (values.size() <= std::max({x,y,z}) || (timed && values.size() <= std::max(week,tow)))
                throw std::runtime_error("incomplete reference CSV row");
            if (quality < fields.size()) {
                if (quality >= values.size()) throw std::runtime_error("missing reference quality");
                if (input_integer<int>(values[quality]) != 1) continue;
            }
            ReferenceSample sample;
            if (timed) {
                sample.week = input_integer<int>(values[week],-1);
                sample.tow = input_real(values[tow]);
                if (sample.week < 0 || sample.week >= 65536 ||
                    !std::isfinite(sample.tow) || sample.tow < 0 || sample.tow >= 604800)
                    throw std::runtime_error("invalid GPS time in reference CSV");
            } else if (!samples.empty()) {
                throw std::runtime_error("static reference CSV must contain one point");
            }
            sample.origin = from_xyz(input_real(values[x]),input_real(values[y]),input_real(values[z]),up);
            samples.push_back(sample);
        }
    }

    void read_sinex(std::istream &input, const char *station, double up)
    {
        if (!station || strlen(station) != 4)
            throw std::runtime_error("SINEX needs --reference-station followed by a four-character site code");
        bool in_estimate = false;
        std::array<double,3> xyz{NAN,NAN,NAN};
        std::string line, solution;
        while (std::getline(input,line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line == "+SOLUTION/ESTIMATE") in_estimate = true;
            else if (line == "-SOLUTION/ESTIMATE") break;
            else if (in_estimate && !line.empty() && line.front() != '*') {
                int index, constraint;
                std::string component, site, point, number, epoch, unit;
                double value;
                std::istringstream row(line);
                if (!(row >> index >> component >> site >> point >> number >> epoch >> unit >> constraint >> value) ||
                    strcasecmp(site.c_str(),station) || unit != "m") continue;
                if (component.size() != 4 || component.compare(0,3,"STA")) continue;
                const auto axis = std::string_view("XYZ").find(component.back());
                if (axis == std::string_view::npos) continue;
                const auto identity = point + "/" + number + "/" + epoch;
                if (!solution.empty() && solution != identity)
                    throw std::runtime_error("multiple SINEX solutions for the reference station");
                if (std::isfinite(xyz[axis])) throw std::runtime_error("duplicate SINEX coordinate");
                solution = identity;
                xyz[axis] = value;
            }
        }
        samples.push_back({0,0,from_xyz(xyz[0],xyz[1],xyz[2],up)});
    }

    void read_gpst_position_solution(std::istream &input, std::string header, double up)
    {
        bool gpst = false, xyz = false, llh = false;
        do {
            gpst = gpst || header.find("GPST") != header.npos;
            xyz = xyz || header.find("x-ecef(m)") != header.npos;
            llh = llh || header.find("latitude(deg)") != header.npos;
        } while (std::getline(input,header) && (trim(header).empty() || trim(header).front() == '%'));
        if (!gpst || (!xyz && !llh))
            throw std::runtime_error("Position solution requires GPST and ECEF XYZ or latitude/longitude/ellipsoidal height");
        timed = true;
        do {
            if (trim(header).empty() || trim(header).front() == '%') continue;
            int year, month, day, hour, minute, quality;
            double seconds, a, b, c;
            int offset = 0;
            if (sscanf(header.c_str(),"%d/%d/%d %d:%d:%lf%n",&year,&month,&day,&hour,&minute,&seconds,&offset) != 6 ||
                sscanf(header.c_str()+offset,"%lf %lf %lf %d",&a,&b,&c,&quality) != 4)
                throw std::runtime_error("invalid GPST .pos data row");
            if (quality != 1) continue;
            if (year < 1980 || year > 2199 || month < 1 || month > 12 || day < 1 || day > 31 ||
                hour < 0 || hour > 23 || minute < 0 || minute > 59 || !std::isfinite(seconds) ||
                seconds < 0 || seconds >= 60)
                throw std::runtime_error("invalid GPST calendar epoch");
            const double ep[] = {double(year),double(month),double(day),double(hour),double(minute),seconds};
            const auto time = epoch2time(ep);
            double checked[6];
            time2epoch(time,checked);
            if (year != checked[0] || month != checked[1] || day != checked[2])
                throw std::runtime_error("invalid GPST calendar date");
            ReferenceSample sample;
            sample.tow = time2gpst(time,&sample.week);
            if (sample.week < 0 || sample.tow < 0)
                throw std::runtime_error("RTK epoch is before GPS epoch");
            double ecef[] = {a,b,c};
            if (llh) {
                if (std::abs(a) > 90 || std::abs(b) > 180)
                    throw std::runtime_error("invalid .pos geodetic coordinates");
                const double pos[] = {a * D2R,b * D2R,c};
                pos2ecef(pos,ecef);
            }
            sample.origin = from_xyz(ecef[0],ecef[1],ecef[2],up);
            samples.push_back(sample);
        } while (std::getline(input,header));
    }

    void load(const char *path, const char *station, double up)
    {
        std::ifstream input(path);
        std::string header;
        if (!std::getline(input,header)) throw std::runtime_error("cannot read reference file");
        if (header.compare(0,3,"\xEF\xBB\xBF") == 0) header.erase(0,3);
        if (header.compare(0,5,"%=SNX") == 0) read_sinex(input,station,up);
        else {
            if (station) throw std::runtime_error("--reference-station is for SINEX");
            if (!header.empty() && header.front() == '%') read_gpst_position_solution(input,header,up);
            else read_csv(input,header,up);
        }
        if (input.bad() || samples.empty()) throw std::runtime_error("no valid reference positions");
        const auto before = [](const auto &a, const auto &b) {
            return std::tie(a.week,a.tow) < std::tie(b.week,b.tow);
        };
        std::sort(samples.begin(),samples.end(),before);
        for (size_t i = 1; i < samples.size(); ++i)
            if (!before(samples[i-1],samples[i])) throw std::runtime_error("duplicate GPS time in reference CSV");
    }

    const ionospp::post::Reference *match(int week, double tow) const
    {
        if (samples.empty()) return nullptr;
        if (!timed) return &samples.front().origin;
        if (week < 0 || !std::isfinite(tow)) return nullptr;
        auto found = std::lower_bound(samples.begin(),samples.end(),std::tie(week,tow),
            [](const auto &sample, const auto &time) { return std::tie(sample.week,sample.tow) < time; });
        const auto distance = [&](const auto &sample) {
            return std::abs((sample.week - week) * 604800.0 + (sample.tow - tow));
        };
        if (found != samples.begin() && (found == samples.end() || distance(*(found-1)) <= distance(*found))) --found;
        return found != samples.end() && distance(*found) <= tolerance ? &found->origin : nullptr;
    }
};
#endif
