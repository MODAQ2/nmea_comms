#include "nmea_comms/typed_publishers.h"

#include <cmath>
#include <cstdlib>
#include <limits>

#include "nmea_msgs/msg/gngns.hpp"
#include "nmea_msgs/msg/gpgga.hpp"
#include "nmea_msgs/msg/gpgll.hpp"
#include "nmea_msgs/msg/gpgsa.hpp"
#include "nmea_msgs/msg/gpgst.hpp"
#include "nmea_msgs/msg/gpgsv.hpp"
#include "nmea_msgs/msg/gphdt.hpp"
#include "nmea_msgs/msg/gprmc.hpp"
#include "nmea_msgs/msg/gpvtg.hpp"
#include "nmea_msgs/msg/gpzda.hpp"
#include "nmea_msgs/msg/hdg.hpp"
#include "nmea_msgs/msg/hdm.hpp"
#include "nmea_msgs/msg/mhu.hpp"
#include "nmea_msgs/msg/mmb.hpp"
#include "nmea_msgs/msg/mta.hpp"
#include "nmea_msgs/msg/mwd.hpp"
#include "nmea_msgs/msg/ths.hpp"
#include "nmea_msgs/msg/tirot.hpp"
#include "nmea_msgs/msg/vwr.hpp"
#include "nmea_msgs/msg/vwt.hpp"
#include "nmea_msgs/msg/wimda.hpp"
#include "nmea_msgs/msg/wimwv.hpp"
#include "nmea_msgs/msg/xdr.hpp"

namespace
{

using Fields = TypedPublishers::Fields;

const double NaN = std::numeric_limits<double>::quiet_NaN();

// Typed access to the comma separated data fields of a sentence. Missing or
// empty fields yield NaN (floating point), 0 (integers) or "" (strings);
// non-empty fields that cannot be parsed clear `ok`.
class Reader
{
public:
  explicit Reader(const Fields& fields) : fields_(fields) {}

  bool ok() const { return ok_; }

  const std::string& str(size_t i) const
  {
    static const std::string empty;
    return i < fields_.size() ? fields_[i] : empty;
  }

  bool has(size_t i) const { return !str(i).empty(); }

  double dbl(size_t i)
  {
    const std::string& s = str(i);
    if (s.empty())
    {
      return NaN;
    }
    char* end = nullptr;
    double v = std::strtod(s.c_str(), &end);
    if (*end != '\0' || !std::isfinite(v))
    {
      ok_ = false;
      return NaN;
    }
    return v;
  }

  float flt(size_t i) { return static_cast<float>(dbl(i)); }

  template <typename T>
  T integer(size_t i)
  {
    double v = dbl(i);
    if (std::isnan(v))
    {
      return 0;
    }
    v = std::round(v);
    if (v < static_cast<double>(std::numeric_limits<T>::min()) ||
        v > static_cast<double>(std::numeric_limits<T>::max()))
    {
      ok_ = false;
      return 0;
    }
    return static_cast<T>(v);
  }

  // hhmmss.ss to seconds since midnight.
  double utc(size_t i)
  {
    double v = dbl(i);
    if (std::isnan(v))
    {
      return NaN;
    }
    double hours = std::floor(v / 10000.0);
    double minutes = std::floor((v - hours * 10000.0) / 100.0);
    double seconds = v - hours * 10000.0 - minutes * 100.0;
    return hours * 3600.0 + minutes * 60.0 + seconds;
  }

  // (d)ddmm.mmmm to unsigned decimal degrees; the hemisphere is carried by
  // the separate direction field.
  double coord(size_t i)
  {
    double v = dbl(i);
    if (std::isnan(v))
    {
      return NaN;
    }
    double degrees = std::floor(v / 100.0);
    return degrees + (v - degrees * 100.0) / 60.0;
  }

private:
  const Fields& fields_;
  bool ok_ = true;
};

bool parse_gga(const Fields& f, nmea_msgs::msg::Gpgga& m)
{
  Reader r(f);
  m.utc_seconds = r.utc(0);
  m.lat = r.coord(1);
  m.lat_dir = r.str(2);
  m.lon = r.coord(3);
  m.lon_dir = r.str(4);
  m.gps_qual = r.integer<uint32_t>(5);
  m.num_sats = r.integer<uint32_t>(6);
  m.hdop = r.flt(7);
  m.alt = r.flt(8);
  m.altitude_units = r.str(9);
  m.undulation = r.flt(10);
  m.undulation_units = r.str(11);
  m.diff_age = r.integer<uint32_t>(12);
  m.station_id = r.str(13);
  return r.ok();
}

bool parse_gll(const Fields& f, nmea_msgs::msg::Gpgll& m)
{
  Reader r(f);
  m.lat = r.coord(0);
  m.lat_dir = r.str(1);
  m.lon = r.coord(2);
  m.lon_dir = r.str(3);
  m.utc_seconds = r.utc(4);
  m.position_status = r.str(5);
  m.mode_indicator = r.str(6);
  return r.ok();
}

bool parse_gns(const Fields& f, nmea_msgs::msg::Gngns& m)
{
  Reader r(f);
  m.utc_seconds = r.utc(0);
  m.lat = r.coord(1);
  m.lat_dir = r.str(2);
  m.lon = r.coord(3);
  m.lon_dir = r.str(4);
  m.mode_indicator = r.str(5);
  m.num_sats = r.integer<uint32_t>(6);
  m.hdop = r.flt(7);
  m.alt = r.flt(8);
  m.geoid_separation = r.flt(9);
  m.diff_age = r.flt(10);
  m.station_id = r.str(11);
  m.nav_status = r.str(12);
  return r.ok();
}

bool parse_gsa(const Fields& f, nmea_msgs::msg::Gpgsa& m)
{
  Reader r(f);
  m.auto_manual_mode = r.str(0);
  m.fix_mode = r.integer<uint8_t>(1);
  for (size_t i = 2; i < 14; ++i)
  {
    if (r.has(i))
    {
      m.sv_ids.push_back(r.integer<uint8_t>(i));
    }
  }
  m.pdop = r.flt(14);
  m.hdop = r.flt(15);
  m.vdop = r.flt(16);
  return r.ok();
}

bool parse_gst(const Fields& f, nmea_msgs::msg::Gpgst& m)
{
  Reader r(f);
  m.utc_seconds = r.utc(0);
  m.rms = r.flt(1);
  m.semi_major_dev = r.flt(2);
  m.semi_minor_dev = r.flt(3);
  m.orientation = r.flt(4);
  m.lat_dev = r.flt(5);
  m.lon_dev = r.flt(6);
  m.alt_dev = r.flt(7);
  return r.ok();
}

bool parse_gsv(const Fields& f, nmea_msgs::msg::Gpgsv& m)
{
  Reader r(f);
  m.n_msgs = r.integer<uint8_t>(0);
  m.msg_number = r.integer<uint8_t>(1);
  m.n_satellites = r.integer<uint8_t>(2);
  // Up to four satellites of (prn, elevation, azimuth, snr); a trailing
  // signal id field (NMEA 4.10) is ignored.
  for (size_t i = 3; i + 3 < f.size() && m.satellites.size() < 4; i += 4)
  {
    if (!r.has(i))
    {
      continue;
    }
    nmea_msgs::msg::GpgsvSatellite sat;
    sat.prn = r.integer<uint8_t>(i);
    sat.elevation = r.integer<uint8_t>(i + 1);
    sat.azimuth = r.integer<uint16_t>(i + 2);
    sat.snr = r.has(i + 3) ? r.integer<int8_t>(i + 3) : -1;
    m.satellites.push_back(sat);
  }
  return r.ok();
}

bool parse_hdt(const Fields& f, nmea_msgs::msg::Gphdt& m)
{
  Reader r(f);
  m.heading = r.dbl(0);
  m.rel_to = r.str(1);
  return r.ok();
}

bool parse_rmc(const Fields& f, nmea_msgs::msg::Gprmc& m)
{
  Reader r(f);
  m.utc_seconds = r.utc(0);
  m.position_status = r.str(1);
  m.lat = r.coord(2);
  m.lat_dir = r.str(3);
  m.lon = r.coord(4);
  m.lon_dir = r.str(5);
  m.speed = r.flt(6);
  m.track = r.flt(7);
  m.date = r.str(8);
  m.mag_var = r.flt(9);
  m.mag_var_direction = r.str(10);
  m.mode_indicator = r.str(11);
  return r.ok();
}

bool parse_vtg(const Fields& f, nmea_msgs::msg::Gpvtg& m)
{
  Reader r(f);
  m.track_t = r.flt(0);
  m.track_t_ref = r.str(1);
  m.track_m = r.flt(2);
  m.track_m_ref = r.str(3);
  m.speed_n = r.flt(4);
  m.speed_n_unit = r.str(5);
  m.speed_k = r.flt(6);
  m.speed_k_unit = r.str(7);
  m.mode_indicator = r.str(8);
  return r.ok();
}

bool parse_zda(const Fields& f, nmea_msgs::msg::Gpzda& m)
{
  Reader r(f);
  double utc = r.utc(0);
  m.utc_seconds = std::isnan(utc) ? 0 : static_cast<uint32_t>(std::lround(utc));
  m.day = r.integer<uint8_t>(1);
  m.month = r.integer<uint8_t>(2);
  m.year = r.integer<uint16_t>(3);
  m.hour_offset_gmt = r.integer<int8_t>(4);
  m.minute_offset_gmt = r.integer<uint8_t>(5);
  return r.ok();
}

bool parse_hdg(const Fields& f, nmea_msgs::msg::Hdg& m)
{
  Reader r(f);
  m.heading = r.flt(0);
  m.deviation = r.flt(1);
  m.deviation_dir = r.str(2);
  m.variation = r.flt(3);
  m.variation_dir = r.str(4);
  return r.ok();
}

bool parse_hdm(const Fields& f, nmea_msgs::msg::Hdm& m)
{
  Reader r(f);
  m.heading = r.flt(0);
  m.rel_to = r.str(1);
  return r.ok();
}

bool parse_ths(const Fields& f, nmea_msgs::msg::Ths& m)
{
  Reader r(f);
  m.heading = r.flt(0);
  m.mode_indicator = r.str(1);
  return r.ok();
}

bool parse_rot(const Fields& f, nmea_msgs::msg::Tirot& m)
{
  Reader r(f);
  m.rate_of_turn = r.flt(0);
  m.status = r.str(1);
  return r.ok();
}

bool parse_mhu(const Fields& f, nmea_msgs::msg::Mhu& m)
{
  Reader r(f);
  m.relative_humidity = r.flt(0);
  m.absolute_humidity = r.flt(1);
  m.dew_point = r.flt(2);
  m.dew_point_unit = r.str(3);
  return r.ok();
}

bool parse_mmb(const Fields& f, nmea_msgs::msg::Mmb& m)
{
  Reader r(f);
  m.pressure_inhg = r.flt(0);
  m.pressure_inhg_unit = r.str(1);
  m.pressure_bars = r.flt(2);
  m.pressure_bars_unit = r.str(3);
  return r.ok();
}

bool parse_mta(const Fields& f, nmea_msgs::msg::Mta& m)
{
  Reader r(f);
  m.temperature = r.flt(0);
  m.temperature_unit = r.str(1);
  return r.ok();
}

bool parse_mwd(const Fields& f, nmea_msgs::msg::Mwd& m)
{
  Reader r(f);
  m.wind_dir_true = r.flt(0);
  m.wind_dir_true_ref = r.str(1);
  m.wind_dir_magnetic = r.flt(2);
  m.wind_dir_magnetic_ref = r.str(3);
  m.wind_speed_knots = r.flt(4);
  m.wind_speed_knots_unit = r.str(5);
  m.wind_speed_ms = r.flt(6);
  m.wind_speed_ms_unit = r.str(7);
  return r.ok();
}

template <typename Msg>
bool parse_wind_vector(const Fields& f, Msg& m)
{
  Reader r(f);
  m.wind_angle = r.flt(0);
  m.wind_dir = r.str(1);
  m.wind_speed_knots = r.flt(2);
  m.wind_speed_knots_unit = r.str(3);
  m.wind_speed_ms = r.flt(4);
  m.wind_speed_ms_unit = r.str(5);
  m.wind_speed_kmh = r.flt(6);
  m.wind_speed_kmh_unit = r.str(7);
  return r.ok();
}

bool parse_mda(const Fields& f, nmea_msgs::msg::Wimda& m)
{
  Reader r(f);
  m.pressure_inhg = r.flt(0);
  m.pressure_inhg_unit = r.str(1);
  m.pressure_bars = r.flt(2);
  m.pressure_bars_unit = r.str(3);
  m.air_temp = r.flt(4);
  m.air_temp_unit = r.str(5);
  m.water_temp = r.flt(6);
  m.water_temp_unit = r.str(7);
  m.relative_humidity = r.flt(8);
  m.absolute_humidity = r.flt(9);
  m.dew_point = r.flt(10);
  m.dew_point_unit = r.str(11);
  m.wind_dir_true = r.flt(12);
  m.wind_dir_true_ref = r.str(13);
  m.wind_dir_magnetic = r.flt(14);
  m.wind_dir_magnetic_ref = r.str(15);
  m.wind_speed_knots = r.flt(16);
  m.wind_speed_knots_unit = r.str(17);
  m.wind_speed_ms = r.flt(18);
  m.wind_speed_ms_unit = r.str(19);
  return r.ok();
}

bool parse_mwv(const Fields& f, nmea_msgs::msg::Wimwv& m)
{
  Reader r(f);
  m.wind_angle = r.flt(0);
  m.reference = r.str(1);
  m.wind_speed = r.flt(2);
  m.wind_speed_units = r.str(3);
  m.status = r.str(4);
  return r.ok();
}

bool parse_xdr(const Fields& f, nmea_msgs::msg::Xdr& m)
{
  // Measurements are type,value,units,name groups.
  if (f.size() % 4 != 0)
  {
    return false;
  }
  Reader r(f);
  for (size_t i = 0; i < f.size(); i += 4)
  {
    nmea_msgs::msg::XdrMeasurement meas;
    meas.type = r.str(i);
    meas.value = r.dbl(i + 1);
    meas.units = r.str(i + 2);
    meas.name = r.str(i + 3);
    m.measurements.push_back(meas);
  }
  return r.ok();
}

std::vector<std::string> split(const std::string& s)
{
  std::vector<std::string> out;
  size_t start = 0;
  while (true)
  {
    size_t comma = s.find(',', start);
    if (comma == std::string::npos)
    {
      out.push_back(s.substr(start));
      return out;
    }
    out.push_back(s.substr(start, comma - start));
    start = comma + 1;
  }
}

bool checksum_valid(const std::string& body, const std::string& checksum)
{
  if (checksum.size() != 2)
  {
    return false;
  }
  char* end = nullptr;
  unsigned long expected = std::strtoul(checksum.c_str(), &end, 16);
  if (*end != '\0')
  {
    return false;
  }
  unsigned char actual = 0;
  for (char c : body)
  {
    actual ^= static_cast<unsigned char>(c);
  }
  return actual == expected;
}

}  // namespace

TypedPublishers::TypedPublishers(rclcpp::Node::SharedPtr n) : node_(n)
{
  add<nmea_msgs::msg::Gpgga>("GGA", "gpgga", 6, parse_gga);
  add<nmea_msgs::msg::Gpgll>("GLL", "gpgll", 5, parse_gll);
  add<nmea_msgs::msg::Gngns>("GNS", "gngns", 12, parse_gns);
  add<nmea_msgs::msg::Gpgsa>("GSA", "gpgsa", 17, parse_gsa);
  add<nmea_msgs::msg::Gpgst>("GST", "gpgst", 8, parse_gst);
  add<nmea_msgs::msg::Gpgsv>("GSV", "gpgsv", 3, parse_gsv);
  add<nmea_msgs::msg::Gphdt>("HDT", "gphdt", 1, parse_hdt);
  add<nmea_msgs::msg::Gprmc>("RMC", "gprmc", 9, parse_rmc);
  add<nmea_msgs::msg::Gpvtg>("VTG", "gpvtg", 8, parse_vtg);
  add<nmea_msgs::msg::Gpzda>("ZDA", "gpzda", 4, parse_zda);
  add<nmea_msgs::msg::Hdg>("HDG", "hdg", 5, parse_hdg);
  add<nmea_msgs::msg::Hdm>("HDM", "hdm", 1, parse_hdm);
  add<nmea_msgs::msg::Ths>("THS", "ths", 1, parse_ths);
  add<nmea_msgs::msg::Tirot>("ROT", "tirot", 2, parse_rot);
  add<nmea_msgs::msg::Mhu>("MHU", "mhu", 4, parse_mhu);
  add<nmea_msgs::msg::Mmb>("MMB", "mmb", 4, parse_mmb);
  add<nmea_msgs::msg::Mta>("MTA", "mta", 2, parse_mta);
  add<nmea_msgs::msg::Mwd>("MWD", "mwd", 8, parse_mwd);
  add<nmea_msgs::msg::Vwr>("VWR", "vwr", 8, parse_wind_vector<nmea_msgs::msg::Vwr>);
  add<nmea_msgs::msg::Vwt>("VWT", "vwt", 8, parse_wind_vector<nmea_msgs::msg::Vwt>);
  add<nmea_msgs::msg::Wimda>("MDA", "wimda", 20, parse_mda);
  add<nmea_msgs::msg::Wimwv>("MWV", "wimwv", 5, parse_mwv);
  add<nmea_msgs::msg::Xdr>("XDR", "xdr", 4, parse_xdr);
}

template <typename Msg>
void TypedPublishers::add(const std::string& formatter, const std::string& topic, size_t min_fields,
                          bool (*parse)(const Fields&, Msg&))
{
  auto pub = node_->create_publisher<Msg>(topic, 10);
  handlers_[formatter] = [pub, min_fields, parse](const Fields& fields, const std_msgs::msg::Header& header,
                                                  const std::string& message_id) {
    if (fields.size() < min_fields)
    {
      return false;
    }
    Msg msg;
    if (!parse(fields, msg))
    {
      return false;
    }
    msg.header = header;
    msg.message_id = message_id;
    pub->publish(msg);
    return true;
  };
}

bool TypedPublishers::publish(const std::string& sentence, const std_msgs::msg::Header& header)
{
  if (sentence.size() < 2 || sentence[0] != '$')
  {
    return false;
  }

  std::string body = sentence.substr(1);
  size_t star = body.find('*');
  if (star != std::string::npos)
  {
    if (!checksum_valid(body.substr(0, star), body.substr(star + 1)))
    {
      return false;
    }
    body.resize(star);
  }

  Fields fields = split(body);
  const std::string address = fields.front();
  // Talker (2 chars) followed by formatter (3 chars); proprietary sentences
  // start with 'P' and are not handled.
  if (address.size() != 5 || address[0] == 'P')
  {
    return false;
  }

  auto handler = handlers_.find(address.substr(2));
  if (handler == handlers_.end())
  {
    return false;
  }

  fields.erase(fields.begin());
  return handler->second(fields, header, "$" + address);
}

void TypedPublishers::reset()
{
  handlers_.clear();
}
