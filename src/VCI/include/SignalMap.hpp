//
// Created by David Ola on 2026-11-24.
//


#include <stdio.h>
#include <fstream>
#include <iostream>
#include <sstream>


#ifndef SIGNALMAP_HPP
#define SIGNALMAP_HPP

using namespace std;

using std::shared_ptr; // in case std is scrapped because of namespace issues
using std::make_shared;

using unordered_hash = std::unordered_map<uint32_t, struct Signal*>;

struct Signal {
  uint32_t arbitration_id;
  string signal_name;

  size_t end_byte;
  size_t start_byte;

  string unit;
  string ecu;

  Signal* next{};

  Signal(
      uint16_t arbitration_id, string signal_name, size_t end_byte,
      size_t start_byte, string unit, string ecu)
          :
      arbitration_id(arbitration_id), signal_name(signal_name), end_byte(end_byte),
      start_byte(start_byte), unit(unit), ecu(ecu) {}
};

class SignalMap {
  using sig = struct Signal;

public:
  shared_ptr<unordered_hash> signal_map = make_shared<unordered_hash>();

  explicit SignalMap(string loc) : loc(loc){};

  /**
  Converts this to a hashmap. The hashmap is sorted by arbitration_id, that includes the pointer to the first signal,
  and that signal includes a pointer to the next signal and so on

  So I first translate the bits of the aribtration_id, then I jump to the payload. And then I would separate the payload
  by the signal. And then I would construct the message as I move from signal -> signal -> end
  **/
  int hash_map_converter() const; // promise the compiler that I won't edit the member variables

  /**

  **/
  unordered_hash* serialize_map() const;

  /**

  **/
  unordered_hash* derserialize_map(string loc) const;

private:
  const string loc;
};

#endif //SIGNALMAP_H
