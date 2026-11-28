struct Signal {
  uint16_t arbitration_id;
  string signal_name;

  size_t end_byte;
  size_t start_byte;

  string unit;
  string ecu;

  Signal* next;

  Signal(uint16_t arbitration_id, std::string signal_name, size_t end_byte,
       size_t start_byte, std::string unit, std::string ecu)
    : arbitration_id(arbitration_id), signal_name(signal_name),
      end_byte(end_byte), start_byte(start_byte),
      unit(unit), ecu(ecu), next(nullptr) {}
};

class SignalMap {
public:
  using signal_map = std::unordered_map<uint16_t, struct signal*>;
  using sig = struct signal;

  SignalMap(string loc): loc(loc);
  signal_map* hash_map_converter(char* fp);
  sign
private:
};