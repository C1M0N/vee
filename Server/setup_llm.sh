#!/bin/bash
# 在树莓派上安装 ollama 并下载 Phi-4-mini
# 运行方式：bash Code/Server/setup_llm.sh
#
# 约需下载 2.5 GB，请确保有足够存储空间和网络连接

set -e

echo "=== [1/2] 安装 ollama ==="
curl -fsSL https://ollama.com/install.sh | sh

echo ""
echo "=== 启动 ollama 服务 ==="
ollama serve &
OLLAMA_PID=$!
echo "    等待服务就绪…"
sleep 3

echo ""
echo "=== [2/2] 下载 Phi-4-mini 模型（约 2.5 GB）==="
echo "    请耐心等待，下载完成前不要关闭终端…"
ollama pull phi4-mini

echo ""
echo "=== 安装完成 ==="
echo ""
echo "启动步骤："
echo "  1. 启动 ollama 服务（后台运行）："
echo "       ollama serve &"
echo ""
echo "  2. 启动自然语言控制服务："
echo "       sudo python3 Code/Server/llm_control.py"
echo ""
echo "  3. 在 Mac 上连接："
echo "       python3 Code/Client/nl_control.py"
echo ""
echo "模型验证（可选）："
echo "  ollama run phi4-mini '你好'"
