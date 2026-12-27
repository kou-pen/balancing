#!/bin/bash
# MCP許可済みのコマンド名を維持。任意の引数・パスは受け取らない。
[[ $# == 0 && EUID != 0 ]] || exit 2
exec /bin/bash /usr/local/libexec/balancing-vcan-runner/request.sh --installed
