///g++ -std=c++17 -O2 -Wall -Wextra ev2_binary_to_json.cpp -o ev2_binary_to_json

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

// Convert EV2 serial frames listed as "ev2" in session.json to analyze.py JSON.
namespace {
using Bytes = std::vector<uint8_t>;
uint16_t u16(const Bytes&b,size_t p){
    return uint16_t(b[p]) | (uint16_t(b[p + 1]) << 8);
}
int16_t i16(const Bytes&b,size_t p){
    uint16_t x = u16(b,p);
    int16_t v;
    std::memcpy(&v,&x,2);
    return v;
}
uint32_t u32(const Bytes&b,size_t p){
    return uint32_t(b[p]) | (uint32_t(b[p + 1]) << 8) | (uint32_t(b[p + 2]) << 16) | (uint32_t(b[p + 3]) << 24);
}
int32_t i32(const Bytes&b,size_t p){
    uint32_t x = u32(b,p);
    int32_t v;
    std::memcpy(&v,&x,4);
    return v;
}
float f32(const Bytes&b,size_t p){
    uint32_t x = u32(b,p);
    float v;
    std::memcpy(&v,&x,4);
    return v;
}
uint16_t crc16(const Bytes&b,size_t a,size_t z){
    uint16_t c = 0xffff;
    for (; a < z; ++a) {
        c ^= uint16_t(b[a]) << 8;
        for (int k = 0; k < 8; ++k) {
            c = (c & 0x8000)?uint16_t((c << 1) ^ 0x1021):uint16_t(c << 1);
        }
    } return c;
}
std::string quote(const std::string&s){
    std::ostringstream o;
    o << '"';
    for (unsigned char c:s) {
        if (c == '"') {
            o << "\\\"";
        }
        else if (c == '\\') {
            o << "\\\\";
        }
        else if (c == '\n') {
            o << "\\n";
        }
        else if (c == '\r') {
            o << "\\r";
        }
        else if (c == '\t') {
            o << "\\t";
        }
        else if (c < 32) {
            o << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(c) << std::dec;
        }
        else{
            o << char(c);
        }
    } return o.str() + '"';
}
std::string num(double x){
    if (!std::isfinite(x)) {
        return "null";
    }
    std::ostringstream o;
    o << std::setprecision(9) << x;
    return o.str();
}
int64_t days_from_civil(int y,unsigned m,unsigned d){
    y -= m <= 2;
    const int era = (y >= 0?y:y - 399) / 400;
    const unsigned yoe = unsigned(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2?unsigned(-3):9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return int64_t(era) * 146097 + doe - 719468;
}
bool utc_us(const Bytes&b,size_t p,int64_t&out){
    int y = u16(b,p + 20);
    unsigned mo = b[p + 22],d = b[p + 23],h = b[p + 24],mi = b[p + 25],s = b[p + 26],sub = b[p + 27];
    if (y <= 1970 || mo < 1 || mo > 12 || d < 1 || d > 31 || h > 23 || mi > 59 || s > 60 || sub > 99) {
        return false;
    }
    out = (days_from_civil(y,mo,d) * 86400 + h * 3600 + mi * 60 + s) * 1000000LL + sub * 10000LL;
    return true;
}
using Anchor = std::pair<int64_t,int64_t>; // uptime us, Unix us
bool read_anchor(const Bytes& b, size_t p, Anchor& anchor){
    const uint32_t enb = u32(b,p + 16);
    int64_t utc;
    if (!(enb & 1u) || !utc_us(b,p,utc)) {
        return false;
    }
    const uint32_t sys = u32(b,p + 8);
    const uint32_t latency = (enb & (1u << 13)) ? u16(b,p + 112) : 0;
    const int64_t measurement_ms = int64_t(sys) - latency;
    if (measurement_ms < 0) {
        return false;
    }
    anchor = {measurement_ms * 1000, utc};
    return true;
}
using Fields = std::vector<std::pair<std::string,std::string> >;
void add(Fields&f,const std::string&k,double x){
    f.emplace_back(k,num(x));
}
std::string fields_json(const Fields&f){
    std::string s = "{";
    for (size_t i = 0; i < f.size(); ++i) {
        if (i) {
            s += ", ";
        }
        s += quote(f[i].first) + ": " + f[i].second;
    } return s + "}";
}
bool decode(const Bytes&b,size_t p,uint8_t cmd,std::string&kind,Fields&f,Fields&heading,double latest_pitch_deg){
    if (cmd == 0x10) {
        kind = "euler";
        f.emplace_back("device_timestamp_us",std::to_string(uint64_t(u32(b,p + 4)) * 1000));
        const double deg_to_rad = 3.14159265358979323846 / 180.0;
        add(f,"roll_rad",f32(b,p + 16) * deg_to_rad);
        add(f,"pitch_rad",f32(b,p + 12) * deg_to_rad);
        add(f,"yaw_rad",f32(b,p + 8) * deg_to_rad);
        return true;
    }
    if (cmd == 0x11) {
        kind = "quaternion";
        f.emplace_back("device_timestamp_us",std::to_string(uint64_t(u32(b,p + 4)) * 1000));
        for (int i = 0; i < 4; ++i) {
            add(f,std::string(1,"wxyz"[i]),f32(b,p + 8 + 4 * i));
        }
        return true;
    }
    if (cmd == 0x12) {
        kind = "imu";
        f.emplace_back("device_timestamp_us",std::to_string(uint64_t(u32(b,p + 4)) * 1000));
        const double rad = 3.14159265358979323846 / 180.;
        // Sensor axes are X=up, Y=right, Z=back. FRD is forward, right, down.
        const double gx = f32(b,p + 8) * rad;
        const double gy = f32(b,p + 12) * rad;
        const double gz = f32(b,p + 16) * rad;
        const double ax = f32(b,p + 20);
        const double ay = f32(b,p + 24);
        const double az = f32(b,p + 28);
        add(f,"gx",-gz);
        add(f,"gy",gy);
        add(f,"gz",-gx);
        add(f,"ax",-az);
        add(f,"ay",ay);
        add(f,"az",-ax);
        add(f,"temperature_raw",i16(b,p + 32));
        return true;
    }
    if (cmd == 0x14) {
        kind = "fusion";
        f.emplace_back("device_timestamp_us",std::to_string(uint64_t(u32(b,p + 4)) * 1000));
        add(f,"latitude_raw",i32(b,p + 8));
        add(f,"longitude_raw",i32(b,p + 12));
        add(f,"altitude",f32(b,p + 16));
        add(f,"course",f32(b,p + 20));
        add(f,"velocity",f32(b,p + 24));
        f.emplace_back("confidence",num(b[p + 28] / 255.));
        f.emplace_back("reliability",num(b[p + 29] / 255.));
        return true;
    }
    if (cmd != 0x18) {
        return false;
    }
    kind = "gps_position";
    const uint32_t enb = u32(b,p + 16);
    uint32_t systime = u32(b,p + 8);
    uint32_t latency = (enb & (1u << 13))?u16(b,p + 112):0;
    int64_t meas_ms = int64_t(systime) - latency;
    if (meas_ms < 0) {
        meas_ms = 0;
    }
    f.emplace_back("device_timestamp_us",std::to_string(meas_ms * 1000));
    add(f,"timestamp_ms",u32(b,p + 4));
    add(f,"systime_ms",systime);
    add(f,"receiver",b[p + 12]);
    add(f,"fix_type",b[p + 13]);
    add(f,"sat_cnt",b[p + 14]);
    add(f,"sat_view_cnt",b[p + 15]);
    add(f,"enb",enb);
    add(f,"year",u16(b,p + 20));
    for (int i = 0; i < 6; ++i) {
        const char* keys[] = {"month","day","hour","minute","second","subsec_raw"};
        add(f,keys[i],b[p + 22 + i]);
    } add(f,"latitude",i32(b,p + 28) * 1e-7);
    add(f,"longitude",i32(b,p + 32) * 1e-7);
    const char* floats[] = {"altitude","geoid","course","velocity","up_velocity","accuracy","alt_accuracy","spd_accuracy","dir_accuracy","up_spd_accuracy","major_axis","minor_axis","orient","hdop","pdop","vdop","heading","heading_accuracy","diff_age_s"};
    for (int i = 0; i < 19; ++i) {
        add(f,floats[i],f32(b,p + 36 + 4 * i));
    }
    const double horizontal_accuracy = f32(b,p + 56);
    const double vertical_accuracy = f32(b,p + 60);
    if (enb & (1u << 5)) {
        add(f,"latitude_accuracy_m",horizontal_accuracy);
        add(f,"longitude_accuracy_m",horizontal_accuracy);
    }
    if (enb & (1u << 8)) {
        add(f,"altitude_accuracy_m",vertical_accuracy);
    }
    add(f,"latency_ms",u16(b,p + 112));
    add(f,"sv_type",u16(b,p + 114));
    const char* tail[] = {"data_exist","pos_fix_mode","fix_indicator","vel_fix_mode","status","version","hdg_sol","reserved"};
    for (int i = 0; i < 8; ++i) {
        add(f,tail[i],b[p + 116 + i]);
    }
    add(f,"baseline_m",f32(b,p + 124));
    add(f,"baseline_accuracy_m",f32(b,p + 128));
    if (enb & (1u << 12)) {
        heading.emplace_back("device_timestamp_us",std::to_string(meas_ms * 1000));
        add(heading,"true_heading_deg",f32(b,p + 100));
        add(heading,"true_heading_accuracy_deg",f32(b,p + 104));
        if (std::isfinite(latest_pitch_deg)) {
            add(heading,"pitch_deg",latest_pitch_deg);
        }
    }
    return true;
}
}
int main(int argc,char** argv){
    if (argc < 2 || argc > 3) {
        std::cerr << "Usage: " << argv[0] << " session.json [output.json]\n";
        return 2;
    } std::string session = argv[1];
    std::ifstream sf(session);
    if (!sf) {
        std::cerr << "Cannot open session: " << session << "\n";
        return 1;
    } std::string meta((std::istreambuf_iterator<char>(sf)),{});
    std::smatch m;
    std::regex obj(R"(\{[^{}]*\"name\"\s*:\s*\"ev2\"[^{}]*\})");
    if (!std::regex_search(meta,m,obj)) {
        std::cerr << "No ev2 entry in session.json\n";
        return 1;
    } std::smatch fm;
    std::string entry = m.str();
    if (!std::regex_search(entry,fm,std::regex(R"(\"file\"\s*:\s*\"([^\"]+)\")"))) {
        std::cerr << "ev2 entry has no file\n";
        return 1;
    } size_t slash = session.find_last_of("/\\");
    std::string input = (slash == std::string::npos?"":session.substr(0,slash + 1)) + fm[1].str();
    std::string output = argc == 3?argv[2]:input + ".json";
    std::ifstream in(input,std::ios::binary);
    if (!in) {
        std::cerr << "Cannot open ev2 bin: " << input << "\n";
        return 1;
    } Bytes b((std::istreambuf_iterator<char>(in)),{});
    std::ofstream out(output);
    if (!out) {
        std::cerr << "Cannot create output: " << output << "\n";
        return 1;
    }
    const std::map<uint8_t,int> expected = {{0x10,19},{0x11,23},{0x12,33},{0x14,29},{0x18,131}};
    std::vector<Anchor> anchors;
    for (size_t q = 0; q + 3 <= b.size();) {
        if (b[q] != 0xaa || b[q + 1] != 0x55) {
            ++q;
            continue;
        } size_t n = 3 + b[q + 2];
        if (n < 3 || q + n > b.size()) {
            break;
        }
        if (crc16(b,q,q + n - 2) != u16(b,q + n - 2)) {
            ++q;
            continue;
        } if (b[q + 3] == 0x18 && b[q + 2] == 131) {
            Anchor anchor;
            if (read_anchor(b,q,anchor)) {
                anchors.push_back(anchor);
            }
        } q += n;
    }
    out << "{\n  \"schema_version\": 4,\n  \"device_name\": \"ev2\",\n  \"device_type\": \"ev_series\",\n  \"source_file\": " << quote(input) << ",\n  \"source_bytes\": " << b.size() << ",\n  \"host_rx_timestamp_available\": false,\n  \"notes\": [\"CMD 0x18 GNSS UTC year 1970 or earlier is ignored as a time anchor. The anchor pairs UTC with SYSTIME minus LATENCY when ENB bit 13 is set; otherwise SYSTIME is used. Each valid pair updates the offset for subsequent records. Records before the first pair use that first offset.\",\"CMD 0x13, CAN messages, and configuration messages are omitted. NaN and Infinity are represented by null.\"],\n  \"units\": {\"ev_series\": \"device_timestamp_us uses Unix epoch microseconds when valid CMD 0x18 UTC anchors exist; otherwise it remains device uptime microseconds. Euler angles: rad; heading/course: deg; gyroscope: rad/s; acceleration: m/s^2; latitude/longitude: deg; altitude: m; GNSS velocity: m/s\"},\n  \"records\": [\n";
    std::map<std::string,uint64_t>counts;
    uint64_t crc = 0,lenerr = 0,discard = 0,ignored = 0;
    size_t p = 0;
    bool first = true;
    double latest_pitch_deg = std::numeric_limits<double>::quiet_NaN();
    // Use the first valid pair for records preceding the first GNSS sync.
    int64_t utc_offset_us = anchors.empty() ? 0 : anchors.front().second - anchors.front().first;
    while (p + 1 < b.size()) {
        if (b[p] != 0xaa || b[p + 1] != 0x55) {
            ++p;
            ++discard;
            continue;
        } if (p + 3 > b.size()) {
            break;
        }
        size_t n = 3 + b[p + 2];
        if (b[p + 2] < 3) {
            ++lenerr;
            ++p;
            continue;
        } if (p + n > b.size()) {
            break;
        }
        if (crc16(b,p,p + n - 2) != u16(b,p + n - 2)) {
            ++crc;
            ++p;
            continue;
        } uint8_t cmd = b[p + 3];
        auto it = expected.find(cmd);
        if (it == expected.end()) {
            ++ignored;
            p += n;
            continue;
        } if (b[p + 2] != it->second) {
            ++lenerr;
            p += n;
            continue;
        }
        if (cmd == 0x10) {
            latest_pitch_deg = f32(b,p + 12);
        }
        if (cmd == 0x18) {
            Anchor anchor;
            if (read_anchor(b,p,anchor)) {
                utc_offset_us = anchor.second - anchor.first;
            }
        }
        std::string kind;
        Fields f;
        Fields heading;
        if (!decode(b,p,cmd,kind,f,heading,latest_pitch_deg)) {
            ++ignored;
            p += n;
            continue;
        }
        auto apply_timestamp = [&](Fields& values) {
            auto ts = std::find_if(values.begin(),values.end(),[](const auto&x){
                return x.first == "device_timestamp_us";
            });
            if (ts == values.end()) {
                return;
            }
            int64_t t = std::stoll(ts->second);
            if (!anchors.empty()) {
                ts->second = std::to_string(t + utc_offset_us);
                values.emplace_back("device_timestamp_basis",quote("unix_time_us"));
            } else {
                values.emplace_back("device_timestamp_basis",quote("device_uptime_us"));
            }
        };
        apply_timestamp(f);
        apply_timestamp(heading);
        ++counts[kind];
        out << (first?"":",\n") << "    {\"kind\": " << quote(kind) << ", \"values\": " << fields_json(f) << "}";
        first = false;
        if (!heading.empty()) {
            ++counts["gps_heading"];
            out << ",\n    {\"kind\": \"gps_heading\", \"values\": " << fields_json(heading) << "}";
        }
        p += n;
    }
    uint64_t records = 0;
    for (auto&x:counts) {
        records += x.second;
    }
    out << "\n  ],\n  \"summary\": {\"records\": " << records << ", \"counts_by_kind\": {";
    bool fc = true;
    for (auto&x:counts) {
        if (!fc) {
            out << ", ";
        }
        fc = false;
        out << quote(x.first) << ": " << x.second;
    } out << "}, \"utc_time_sync\": {\"available\": " << (anchors.empty()?"false":"true") << ", \"count\": " << anchors.size() << ", \"first_sync_device_timestamp_us\": " << (anchors.empty()?"null":std::to_string(anchors.front().first)) << ", \"first_sync_unix_timestamp_us\": " << (anchors.empty()?"null":std::to_string(anchors.front().second)) << "}, \"crc_errors\": " << crc << ", \"length_errors\": " << lenerr << ", \"discarded_bytes\": " << discard << ", \"ignored_commands\": " << ignored << ", \"trailing_bytes\": " << (b.size() - p) << "}\n}\n";
    std::cerr << "Wrote " << output << " (" << records << " records, " << crc << " CRC errors)\n";
}
