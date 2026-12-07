#include "fg_net_fdm.hpp"

#include <arpa/inet.h>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

int main(int argc, char **argv) {
	std::string input_path;
	std::string host = "127.0.0.1";
	uint16_t port = 5550;
	double speed = 1.0;

	for (int i = 1; i < argc; ++i) {
		const std::string arg = argv[i];
		if (arg == "--input" && i + 1 < argc) input_path = argv[++i];
		else if (arg == "--host" && i + 1 < argc) host = argv[++i];
		else if (arg == "--port" && i + 1 < argc) port = static_cast<uint16_t>(std::stoul(argv[++i]));
		else if (arg == "--speed" && i + 1 < argc) speed = std::stod(argv[++i]);
		else if (arg == "-h" || arg == "--help") {
			std::cout << "Usage: " << argv[0] << " --input trace.fgfdm [--host 127.0.0.1] [--port 5550] [--speed 1.0]\n";
			return 0;
		}
	}

	if (input_path.empty() || speed <= 0.0) {
		std::cerr << "ERROR: Provide --input <file.fgfdm> and positive --speed.\n";
		return 1;
	}

	std::ifstream in(input_path, std::ios::binary);
	if (!in.is_open()) {
		std::cerr << "ERROR: Cannot open " << input_path << "\n";
		return 1;
	}

	char magic[8]{};
	in.read(magic, sizeof(magic));
	if (!in.good() || std::memcmp(magic, "FGFDM24\0", 8) != 0) {
		std::cerr << "ERROR: Invalid .fgfdm trace header.\n";
		return 1;
	}

	const int sock = ::socket(AF_INET, SOCK_DGRAM, 0);
	if (sock < 0) {
		std::cerr << "ERROR: Failed to create UDP socket.\n";
		return 1;
	}

	sockaddr_in dest{};
	dest.sin_family = AF_INET;
	dest.sin_port = htons(port);
	::inet_pton(AF_INET, host.c_str(), &dest.sin_addr);

	uint64_t prev_t_us = 0;
	bool first = true;
	size_t count = 0;
	uint64_t t_us = 0;
	std::array<uint8_t, sizeof(x500sim::FGNetFDM)> wire{};

	std::cout << "[fg_replay] Streaming " << input_path << " to " << host << ":" << port
		  << " at " << speed << "x...\n";

	while (in.read(reinterpret_cast<char *>(&t_us), sizeof(t_us)) &&
	       in.read(reinterpret_cast<char *>(wire.data()), static_cast<std::streamsize>(wire.size()))) {
		if (!first && t_us > prev_t_us) {
			const auto wait_us = static_cast<int64_t>(static_cast<double>(t_us - prev_t_us) / speed);
			std::this_thread::sleep_for(std::chrono::microseconds(wait_us));
		}
		first = false;
		prev_t_us = t_us;

		(void)::sendto(sock, wire.data(), wire.size(), 0,
			       reinterpret_cast<const sockaddr *>(&dest), sizeof(dest));
		++count;
	}

	::close(sock);
	std::cout << "[fg_replay] Sent " << count << " frames.\n";
	return 0;
}
