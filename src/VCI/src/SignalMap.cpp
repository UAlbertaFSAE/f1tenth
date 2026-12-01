#include <stdio.h>
#include <fstream>
#include <iostream>
#include <sstream>

using std::string;
using std::shared_ptr;

vector<string> split(string line, char delim) {
    vector<string> split_lines;

    stringstream ss(line);

    /*
        the default delimeter is \n. getline() always reads a stream of bytes (a file is a location/pointer to a
        stream of bytes, inside a segment)

        here we set the default delim to be the delim we passed in, which would allow us to be able to split anything!
     */
    string word;
    cout << word << endl;
    while (std::getline(ss, word, delim))
        if (!word.empty())
            split_lines.push_back(word);

    return split_lines;
}

/**
    Converts a dbc file into a file that is easily converted into a hashmap

    Arbitration_ID | Signal Name | End byte | Unit | Node
    173  SG_ INV_Modulation_Index 64 current:A INV
    173  SG_ INV_Modulation_Index 32 newton:Metres INV
    173  SG_ INV_Flux_Weakening_Output 16 current:A` INV
**/
void dbc_converter(char* fp) {
    ifstream inFile;

    std::ifstream is("test_1.dbc", std::ifstream::binary);
    std::ofstream out("signal_mapping_1.txt", std::ofstream::binary);

    if (is) {
        // Outer payload info
        string arbitration_id;
        string ecu;
        uint16_t payload_len;

        string line;

        while (std::getline(is, line)) {
            char* line_chars = line.data();
            vector<string> split_line = split(line, ' ');

            if (split_line.size() == 0)
                continue;

            //Signal info
            if (strcmp(split_line[0].data(), "BO_") == 0)
            {
                arbitration_id = split_line[1].data();
                payload_len = std::stoi(split_line[3]);;
                ecu = split_line[4].data();
                continue;
            }

            if (strcmp(split_line[0].data(), "SG_") == 0)
            {
                string signal_name = split_line[1].data();

                std::string byte_info = split_line[3];
                std::string start_bit = byte_info.substr(0, byte_info.find('|'));

                std::string formatted_line = arbitration_id + " " + signal_name + " "
                                           + start_bit + " " + split_line[6] + " " + ecu;

                out << formatted_line << "\n";
            }
        }
    }
}

int SignalMap::hash_map_converter() const {
    std::ifstream is(loc, std::ifstream::binary);
    if (!is) {
        cout << "Input Stream Error - File was not able to be found" << endl;
        return -1;
    }

    size_t start_byte = 0;

    string line;
    while (std::getline(is, line))
    {
        auto* init_signal = static_cast<struct Signal *>(malloc(sizeof(struct Signal)));

        vector<string> split_line = split(line, ' ');

        if (split_line.size() == 0)
            continue;

        uint16_t arbitration_id = std::stoi(split_line[0]);
        init_signal->arbitration_id = arbitration_id;

        init_signal->signal_name = split_line[2];
        init_signal->end_byte = std::stoi(split_line[3]);

        init_signal->unit = split_line[4];
        init_signal->ecu = split_line[5];

        if (!map->contains(arbitration_id)) {
            std::pair signal_pair(arbitration_id, init_signal);
            map->insert(signal_pair);
            continue;
        }

        struct Signal* curr = map->at(arbitration_id);
        while (curr->next != nullptr)
            curr = curr->next;

        curr->next = init_signal;
        start_byte += init_signal->end_byte;
    }

    return 1;
}
