# Qt Network, for the live connection only (live_server.cpp): a socket on 127.0.0.1 that the person turns on in the
# window (Scripts > Live Connection) for scripts and AI assistants. No TLS, no outside connections. Kept in this file
# so tools/hygiene/check_network_calls.py can allow exactly this use (docs/privacy.md lists it).
find_package(Qt6 REQUIRED COMPONENTS Network)
