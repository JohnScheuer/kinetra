#include "kinetra/telemetry.hpp"
#include <cstdarg>
#include <sstream>

namespace kinetra {

std::string telemetryCsvHeader() {
  std::ostringstream o;
  o << "t";
  for (int i = 0; i < kDof; ++i) o << ",q" << i + 1;
  for (int i = 0; i < kDof; ++i) o << ",qd" << i + 1;
  for (int i = 0; i < kDof; ++i) o << ",tau_req" << i + 1;
  for (int i = 0; i < kDof; ++i) o << ",tau_cmd" << i + 1;
  o << ",tcp_x,tcp_y,tcp_z,ref_x,ref_y,ref_z,true_x,true_y,true_z,pos_err,rot_err";
  o << ",fe_x,fe_y,fe_z,ft_x,ft_y,ft_z,ne_x,ne_y,ne_z,nt_x,nt_y,nt_z,fe_n,ft_n,fdes_n,ctrl_us,tick_us";
  o << ",contact_state,safety_state,fault_bits,phase,in_contact_est,saturated,link_collision,tool_contacts,safety_valid,fault_valid";
  for (int i = 0; i < 9; ++i) o << ",ref_R" << i;
  return o.str();
}

std::string telemetryCsvRow(const TelemetryFrame& f) {
  std::ostringstream o;
  o.precision(9);
  o << f.t;
  for (double v : f.q) o << "," << v;
  for (double v : f.qd) o << "," << v;
  for (double v : f.tau_req) o << "," << v;
  for (double v : f.tau_cmd) o << "," << v;
  for (double v : f.tcp) o << "," << v;
  for (double v : f.ref) o << "," << v;
  for (double v : f.tcp_true) o << "," << v;
  o << "," << f.pos_err << "," << f.rot_err;
  for (double v : f.f_est) o << "," << v;
  for (double v : f.f_true) o << "," << v;
  for (double v : f.n_est) o << "," << v;
  for (double v : f.n_true) o << "," << v;
  o << "," << f.f_est_n << "," << f.f_true_n << "," << f.f_des_n << "," << f.ctrl_us << "," << f.tick_us;
  o << "," << f.contact_state << "," << f.safety_state << "," << f.fault_bits << "," << f.phase << ","
    << f.in_contact_est << "," << f.saturated << "," << f.link_collision << "," << f.tool_contacts
    << "," << f.safety_valid << "," << f.fault_valid;
  for (double v : f.ref_R) o << "," << v;
  return o.str();
}

CsvWriter::CsvWriter(const std::string& path) {
  f_ = std::fopen(path.c_str(), "w");
  if (f_) std::fprintf(f_, "%s\n", telemetryCsvHeader().c_str());
}
CsvWriter::~CsvWriter() { if (f_) std::fclose(f_); }
void CsvWriter::write(const TelemetryFrame& f) { if (f_) std::fprintf(f_, "%s\n", telemetryCsvRow(f).c_str()); }

const char* phaseName(int p) {
  static const char* n[] = {"tare", "reposition", "approach", "contact", "track", "search", "insert", "retreat", "hold", "done", "fault"};
  return (p >= 0 && p < 11) ? n[p] : "?";
}

}  // namespace kinetra
