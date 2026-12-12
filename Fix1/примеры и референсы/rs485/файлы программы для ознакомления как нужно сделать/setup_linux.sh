#!/usr/bin/env bash
# ============================================================
#  Modbus Sniffer GUI - setup for Linux (Ubuntu/Debian/Raspberry OS и др.)
#  Запуск из папки, где лежит modbus_sniffer.py:
#      bash setup_linux.sh
#  Ставит зависимости и создаёт ярлык на рабочем столе и в меню программ.
# ============================================================
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY_SCRIPT="$SCRIPT_DIR/modbus_sniffer.py"

[ -f "$PY_SCRIPT" ] || {
    echo "[ERROR] modbus_sniffer.py не найден рядом с setup_linux.sh"; exit 1; }

command -v python3 >/dev/null || {
    echo "[ERROR] python3 не найден. Установите: sudo apt install python3 python3-pip python3-venv"; exit 1; }

# ---------- 1. Интерпретатор Python -------------------------------------------
PYBIN=""
if python3 -c "import serial, PySide6" >/dev/null 2>&1; then
    PYBIN="$(command -v python3)"
    echo "[1/4] Зависимости уже установлены для системного python3 - OK"
else
    VENV="$SCRIPT_DIR/.venv-sniffer"
    echo "[1/4] Создаю виртуальное окружение: $VENV"
    if [ ! -x "$VENV/bin/python" ]; then
        python3 -m venv "$VENV" || {
            echo "[ERROR] Не удалось создать venv. Установите: sudo apt install python3-venv"; exit 1; }
    fi
    echo "      Устанавливаю pyserial + PySide6 (1-2 минуты)..."
    "$VENV/bin/python" -m pip install --quiet --upgrade pip
    "$VENV/bin/python" -m pip install --quiet pyserial PySide6-Essentials || {
        echo "[ERROR] pip install не удался, проверьте интернет"; exit 1; }
    PYBIN="$VENV/bin/python"
fi

# ---------- 2. Права на последовательные порты ---------------------------------
echo "[2/4] Права на порты (группа dialout)"
if id -nG "$USER" 2>/dev/null | grep -qw dialout; then
    echo "      Пользователь уже в dialout - OK"
else
    sudo -n usermod -aG dialout "$USER" 2>/dev/null \
        && echo "      Добавлен - нужен перелогин (выйти из сеанса и войти)" \
        || echo "      Выполните вручную:  sudo usermod -aG dialout $USER   (затем перелогин)"
fi

# ---------- 3. Ярлык ------------------------------------------------------------
echo "[3/4] Создаю ярлык (рабочий стол + меню программ)"
DESKTOP_DIR=""
if command -v xdg-user-dir >/dev/null 2>&1; then
    DESKTOP_DIR="$(xdg-user-dir DESKTOP 2>/dev/null)"
fi
[ -z "$DESKTOP_DIR" ] && DESKTOP_DIR="$HOME/Desktop"
mkdir -p "$DESKTOP_DIR"

DESKTOP_FILE="$DESKTOP_DIR/modbus-sniffer-gui.desktop"
cat > "$DESKTOP_FILE" <<EOF
[Desktop Entry]
Type=Application
Version=1.0
Name=Modbus Sniffer GUI
GenericName=RS-485 bus monitor
Comment=Пассивный монитор шины Modbus RTU / RS-485
Exec="${PYBIN}" "${PY_SCRIPT}" --gui
Path=${SCRIPT_DIR}
Icon=network-wired
Terminal=false
StartupNotify=true
Categories=Development;Electronics;Engineering;
EOF

MENU_DIR="$HOME/.local/share/applications"
mkdir -p "$MENU_DIR"
cp "$DESKTOP_FILE" "$MENU_DIR/modbus-sniffer-gui.desktop"

chmod +x "$DESKTOP_FILE" 2>/dev/null
gio set "$DESKTOP_FILE" metadata::trusted true 2>/dev/null
update-desktop-database "$MENU_DIR" 2>/dev/null

# ---------- 4. Готово ------------------------------------------------------------
echo "[4/4] Готово!"
echo "      Ярлык: $DESKTOP_FILE"
echo "      Если при двойном клике GNOME спрашивает 'Разрешить запуск' - согласитесь,"
echo "      или ПКМ по ярлыку -> 'Разрешить запуск'."
echo "      Запуск из консоли: \"${PYBIN}\" \"${PY_SCRIPT}\" --gui"
