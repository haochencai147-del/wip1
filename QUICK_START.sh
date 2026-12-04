#!/bin/bash
# 快速启动脚本 - 整个项目一键运行

set -e

PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_DIR"

echo "🚀 ESP32 + Arduino 机械交互系统 - 快速启动"
echo "=============================================="
echo ""

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

# 1. 检查虚拟环境
echo -e "${BLUE}[1/6]${NC} 检查虚拟环境..."
if [ ! -d ".venv" ]; then
    echo -e "${RED}✗ 虚拟环境不存在${NC}"
    exit 1
fi
source .venv/bin/activate
echo -e "${GREEN}✓ 虚拟环境已激活${NC}"

# 2. 检查依赖
echo ""
echo -e "${BLUE}[2/6]${NC} 检查Python依赖..."
python -c "import serial" 2>/dev/null && echo -e "${GREEN}✓ pyserial 已安装${NC}" || {
    echo -e "${YELLOW}! 安装依赖...${NC}"
    pip install -r requirements.txt > /dev/null 2>&1
    echo -e "${GREEN}✓ 依赖已安装${NC}"
}

# 3. 检查配置文件
echo ""
echo -e "${BLUE}[3/6]${NC} 检查配置文件..."
if [ -f "config.json" ]; then
    python -m json.tool config.json > /dev/null 2>&1 && echo -e "${GREEN}✓ config.json 语法正确${NC}" || {
        echo -e "${RED}✗ config.json 语法错误${NC}"
        exit 1
    }
fi

# 4. 查找Arduino串口
echo ""
echo -e "${BLUE}[4/6]${NC} 寻找Arduino串口..."
ARDUINO_PORT=$(python controller.py ports 2>/dev/null | grep -oE "/dev/cu\.[^ ]+" | head -1)
if [ -z "$ARDUINO_PORT" ]; then
    echo -e "${YELLOW}⚠ 未找到Arduino，请检查USB连接${NC}"
    echo "   可用的串口："
    ls /dev/cu.* 2>/dev/null || echo "   (无可用串口)"
else
    echo -e "${GREEN}✓ 找到Arduino: $ARDUINO_PORT${NC}"
fi

# 5. 检查ESP32连接
echo ""
echo -e "${BLUE}[5/6]${NC} 检查ESP32连接..."
if python controller.py status 2>/dev/null | grep -q "arm_big"; then
    echo -e "${GREEN}✓ ESP32 可访问${NC}"
else
    echo -e "${YELLOW}⚠ 无法连接到ESP32 (192.168.4.1)${NC}"
    echo "  请确保:"
    echo "  1. ESP32已通电"
    echo "  2. 已连接到 Arm3x180-C3 Wi-Fi"
fi

# 6. 启动菜单
echo ""
echo -e "${BLUE}[6/6]${NC} 选择启动模式..."
echo ""
echo "1️⃣  干运行测试（仅读传感器，不控制舵机）"
echo "2️⃣  查看系统状态（无运动）"
echo "3️⃣  单轴测试（2°小幅运动）"
echo "4️⃣  启动自动运动（需输入 enable）"
echo "5️⃣  启动自动运动（立即开始）"
echo "6️⃣  长时间展览运行（5小时）"
echo "0️⃣  退出"
echo ""
read -p "请选择 (0-6): " choice

case $choice in
    1)
        echo ""
        echo -e "${YELLOW}启动干运行模式...${NC}"
        echo "(按 Ctrl+C 退出)"
        echo ""
        python controller.py run --dry-run
        ;;
    2)
        echo ""
        echo -e "${YELLOW}查询系统状态...${NC}"
        python controller.py status
        ;;
    3)
        echo ""
        read -p "选择舵机 (arm_big/arm_small/gripper) [arm_big]: " device
        device=${device:-arm_big}
        echo -e "${YELLOW}测试 $device (2°)...${NC}"
        python controller.py test-servo --device "$device" --delta 2 --confirm-safe
        ;;
    4)
        echo ""
        echo -e "${YELLOW}启动自动运动（需要输入 enable）...${NC}"
        if [ -z "$ARDUINO_PORT" ]; then
            python controller.py run --confirm-safe
        else
            python controller.py run --confirm-safe --port "$ARDUINO_PORT"
        fi
        ;;
    5)
        echo ""
        echo -e "${RED}⚠ 警告：舵机将立即开始运动！${NC}"
        echo "确保："
        echo "  ✓ 机械负载已卸载"
        echo "  ✓ 有清晰的运动空间"
        echo "  ✓ 应急断电方案已准备"
        read -p "继续吗? (yes/no) [no]: " confirm
        if [ "$confirm" = "yes" ]; then
            echo -e "${YELLOW}启动自动运动...${NC}"
            if [ -z "$ARDUINO_PORT" ]; then
                .venv/bin/python -u screen_controller.py \
                  --confirm-safe \
                  --enable-auto \
                  --mode normal \
                  --only-axis all
            else
                .venv/bin/python -u screen_controller.py \
                  --confirm-safe \
                  --enable-auto \
                  --mode normal \
                  --only-axis all \
                  --port "$ARDUINO_PORT"
            fi
        else
            echo "已取消"
        fi
        ;;
    6)
        echo ""
        echo -e "${RED}⚠ 警告：将运行5小时！${NC}"
        read -p "继续吗? (yes/no) [no]: " confirm
        if [ "$confirm" = "yes" ]; then
            echo -e "${YELLOW}启动5小时展览模式...${NC}"
            if [ -z "$ARDUINO_PORT" ]; then
                .venv/bin/python -u screen_controller.py \
                  --confirm-safe \
                  --enable-auto \
                  --mode normal \
                  --only-axis all \
                  --no-voice \
                  --duration-seconds 18000
            else
                .venv/bin/python -u screen_controller.py \
                  --confirm-safe \
                  --enable-auto \
                  --mode normal \
                  --only-axis all \
                  --no-voice \
                  --duration-seconds 18000 \
                  --port "$ARDUINO_PORT"
            fi
        else
            echo "已取消"
        fi
        ;;
    0)
        echo "退出"
        ;;
    *)
        echo -e "${RED}无效选择${NC}"
        exit 1
        ;;
esac

echo ""
echo -e "${GREEN}完成${NC}"
