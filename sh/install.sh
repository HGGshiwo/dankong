#!/bin/bash
# ==============================================================================
# Dankong 一键安装脚本
# 用法 (兼容 curl | sh):
#   curl -fsSL <install.sh 的 raw 地址> | sh
#   ROBOT=dog curl -fsSL <url> | sh          # 指定机型
#   GH_PROXY=https://ghproxy.com curl ... | sh  # 走镜像加速
#
# 安装本地已下载的压缩包 (文件名需为 dankong-<robot>-linux-<arch>.tar.gz):
#   sh install.sh /path/to/dankong-dog-linux-arm64.tar.gz
#   PKG=/path/to/xxx.tar.gz sh install.sh
#
# 流程: 下载 (或使用本地包) 最新 GitHub Release 产物 -> 解压到 ./dankong/
#       -> 加执行权限 -> 生成/合并 <robot>-real-config.yaml -> 询问串口写入 mavsdk_url
#       -> 打印启动命令
# 若 ./dankong/ 已存在, 默认提供「升级并自动合并配置」(三方对比旧默认/旧实机/新默认),
# 也可选择清空重装或跳过。
# ==============================================================================
set -e

REPO="HGGshiwo/dankong"
INSTALL_DIR="$PWD/dankong"
TMP_CFG=""

cleanup() {
    [ -n "$TMP_CFG" ] && [ -d "$TMP_CFG" ] && rm -rf "$TMP_CFG"
}
trap cleanup EXIT

log() { echo "[install] $*"; }
die() { echo "[install] ❌ $*" >&2; exit 1; }

# 交互询问 (curl|sh 时 stdin 是脚本本身, 必须从 /dev/tty 读写;
# 兼容 dash: 提示用 printf 输出, read 不用 -p)
ask() {
    printf "%s" "$1" > /dev/tty
    read -r "$2" < /dev/tty
}

# 纯 POSIX sh + awk 三方合并顶层 YAML 配置块:
#   $1: old_base (旧默认模板, 可为空占位文件)
#   $2: old_real (旧实机配置)
#   $3: new_base (新默认模板)
#   $4: out_file (输出的新实机配置)
merge_yaml_config() {
    _old_base="$1"
    _old_real="$2"
    _new_base="$3"
    _out_file="$4"

    awk '
    function norm(s,    t) {
        t = s
        gsub(/[ \t]+\n/, "\n", t)
        sub(/[ \t]+$/, "", t)
        return t
    }
    function first_line(s,    t) {
        t = s
        sub(/\n.*/, "", t)
        return t
    }
    function flush_key(    k, nb) {
        if (cur_key == "") return
        k = cur_key
        if (fidx == 1) {
            base[k] = cur_blk
        } else if (fidx == 2) {
            if (!(k in real)) {
                real_cnt++
                real_order[real_cnt] = k
            }
            real[k] = cur_blk
        } else if (fidx == 3) {
            seen_new[k] = 1
            nb = cur_blk
            if (!(k in real)) {
                print nb
                cnt_add++
                printf "[install]   [+] 新增配置: %s\n", first_line(nb) > "/dev/stderr"
            } else if ((k in base) && norm(base[k]) == norm(nb)) {
                if (norm(real[k]) != norm(base[k])) {
                    print real[k]
                    cnt_keep++
                } else {
                    print nb
                }
            } else if ((k in base) && norm(base[k]) != norm(nb)) {
                if (norm(real[k]) == norm(base[k])) {
                    print nb
                    cnt_upd++
                    printf "[install]   [↑] 更新默认值: %s  (原: %s)\n", first_line(nb), first_line(base[k]) > "/dev/stderr"
                } else if (norm(real[k]) == norm(nb)) {
                    print nb
                } else {
                    print real[k]
                    cnt_conflict++
                    printf "[install]   [!] 配置冲突(已保留旧值): %s  | 新默认: %s\n", first_line(real[k]), first_line(nb) > "/dev/stderr"
                }
            } else {
                if (norm(real[k]) == norm(nb)) {
                    print nb
                } else {
                    print real[k]
                    cnt_keep++
                }
            }
        }
        cur_key = ""
        cur_blk = ""
    }
    FNR == 1 {
        flush_key()
        fidx++
    }
    {
        sub(/\r$/, "")
        if ($0 ~ /^[A-Za-z0-9_.-]+[ \t]*:/) {
            flush_key()
            cur_key = $0
            sub(/[ \t]*:.*$/, "", cur_key)
            cur_blk = $0
        } else if (cur_key != "" && $0 ~ /^[ \t]+[^ \t]/) {
            cur_blk = cur_blk "\n" $0
        } else {
            flush_key()
            if (fidx == 3) {
                print $0
            }
        }
    }
    END {
        flush_key()
        extra_header = 0
        for (i = 1; i <= real_cnt; i++) {
            k = real_order[i]
            if (!(k in seen_new)) {
                if (!extra_header) {
                    print ""
                    print "# --- 保留旧配置中的自定义项 ---"
                    extra_header = 1
                }
                print real[k]
                cnt_extra++
                printf "[install]   [+] 保留自定义项: %s\n", first_line(real[k]) > "/dev/stderr"
            }
        }
        printf "[install] 配置合并完成: 新增 %d 项, 更新默认值 %d 项, 保留用户修改 %d 项, 保留自定义项 %d 项, 冲突 %d 项\n", \
            cnt_add + 0, cnt_upd + 0, cnt_keep + 0, cnt_extra + 0, cnt_conflict + 0 > "/dev/stderr"
    }
    ' "$_old_base" "$_old_real" "$_new_base" > "$_out_file"
}

# --- 本地压缩包: 第一个参数优先, 其次 $PKG ---
PKG="${1:-${PKG:-}}"

# --- 架构探测 (本地包场景下文件名里已含架构, 不强制要求) ---
if [ -z "$PKG" ]; then
    case "$(uname -m)" in
        x86_64)  ARCH="amd64" ;;
        aarch64) ARCH="arm64" ;;
        *) die "不支持的架构: $(uname -m)" ;;
    esac
fi

if [ -n "$PKG" ]; then
    # --- 本地包: 从文件名解析机型 ---
    [ -f "$PKG" ] || die "找不到本地压缩包: $PKG"
    PKG="$(cd "$(dirname "$PKG")" && pwd)/$(basename "$PKG")"  # 转绝对路径
    case "$(basename "$PKG")" in
        dankong-*-linux-*.tar.gz) ;;
        *) die "文件名需为 dankong-<robot>-linux-<arch>.tar.gz: $(basename "$PKG")" ;;
    esac
    _base="$(basename "$PKG")"
    ROBOT="${_base#dankong-}"; ROBOT="${ROBOT%%-linux-*}"
    [ -n "$ROBOT" ] || die "无法从文件名解析机型: $_base"
    log "使用本地压缩包: $PKG (机型: $ROBOT)"
else
    # --- 机型: 环境变量优先, 否则交互询问 (curl|sh 时 stdin 被占用, 从 /dev/tty 读) ---
    ROBOT="${ROBOT:-}"
    if [ -z "$ROBOT" ]; then
        ask "机器人类型 [drone/dog/car/go2] (默认 drone): " ROBOT || ROBOT=""
        ROBOT="${ROBOT:-drone}"
    fi
fi

# --- 已安装检查: 升级合并配置 / 清空重装 / 跳过 ---
UPGRADE_MODE=0
if [ -x "$INSTALL_DIR/dankong" ]; then
    log "检测到已存在安装: $INSTALL_DIR"
    ans=""
    ask "请选择操作: [u] 升级并合并配置 (默认) / [r] 清空重装 / [n] 跳过 [U/r/n]: " ans || ans=""
    case "$ans" in
        ""|u|U|upgrade|UPGRADE)
            UPGRADE_MODE=1
            TMP_CFG="$(mktemp -d)"
            _old_base_src="$INSTALL_DIR/bin/config/${ROBOT}-config.yaml"
            _old_real_src="$INSTALL_DIR/bin/config/${ROBOT}-real-config.yaml"
            if [ -f "$_old_real_src" ]; then
                cp "$_old_real_src" "$TMP_CFG/old-real.yaml"
                if [ -f "$_old_base_src" ]; then
                    cp "$_old_base_src" "$TMP_CFG/old-base.yaml"
                else
                    printf "# empty\n" > "$TMP_CFG/old-base.yaml"
                fi
                log "已暂存旧配置, 准备升级..."
            else
                log "未找到旧的 ${ROBOT}-real-config.yaml, 将按新配置初始化..."
                UPGRADE_MODE=0
            fi
            rm -rf "$INSTALL_DIR"
            ;;
        r|R|reinstall|REINSTALL)
            log "删除旧安装 (清空重装)..."
            rm -rf "$INSTALL_DIR"
            ;;
        *)
            log "跳过安装, 保留现有安装: $INSTALL_DIR"
            log "启动命令: cd $INSTALL_DIR && ./dankong --config config/${ROBOT}-real-config.yaml"
            exit 0
            ;;
    esac
fi
mkdir -p "$INSTALL_DIR"

# --- 下载或复制本地包, 解压到 ./dankong/ ---
if [ -z "$PKG" ]; then
    ASSET="dankong-${ROBOT}-linux-${ARCH}.tar.gz"
    log "目标: $ROBOT / linux-$ARCH -> $ASSET"
    # 固定地址, 自动指向最新 release 的同名资产, 无需查询 API
    URL="https://github.com/$REPO/releases/latest/download/$ASSET"
    # 支持镜像前缀 (国内加速)
    if [ -n "$GH_PROXY" ]; then
        URL="${GH_PROXY%/}/$URL"
    fi
    log "下载: $URL"
    curl -fL --progress-bar -o "$INSTALL_DIR/$ASSET" "$URL"
    PKG="$INSTALL_DIR/$ASSET"
fi
tar -xzf "$PKG" -C "$INSTALL_DIR"
[ -n "${ASSET:-}" ] && rm -f "$PKG"

# --- 可执行文件加权限 ---
chmod +x "$INSTALL_DIR/dankong"
chmod +x "$INSTALL_DIR"/bin/dankong_*_node 2>/dev/null || true

# --- 生成或合并 real 配置 ---
NEW_BASE="$INSTALL_DIR/bin/config/${ROBOT}-config.yaml"
if [ ! -f "$NEW_BASE" ]; then
    die "找不到 bin/config/${ROBOT}-config.yaml"
fi
REAL_CONFIG="$INSTALL_DIR/bin/config/${ROBOT}-real-config.yaml"

if [ "$UPGRADE_MODE" = "1" ] && [ -f "$TMP_CFG/old-real.yaml" ]; then
    cp "$TMP_CFG/old-real.yaml" "${REAL_CONFIG}.bak"
    log "对比并合并配置 (旧配置已备份至 ${ROBOT}-real-config.yaml.bak)..."
    merge_yaml_config "$TMP_CFG/old-base.yaml" "$TMP_CFG/old-real.yaml" "$NEW_BASE" "$REAL_CONFIG"
else
    cp "$NEW_BASE" "$REAL_CONFIG"

    # 串口等连接参数: curl|sh 时必须从 /dev/tty 读取
    TTY_DEV=""
    TTY_BAUD=""
    ask "飞控串口设备 (如 /dev/ttyS5, 直接回车跳过): " TTY_DEV || TTY_DEV=""
    if [ -n "$TTY_DEV" ]; then
        ask "波特率 (默认 115200): " TTY_BAUD || TTY_BAUD=""
        TTY_BAUD="${TTY_BAUD:-115200}"
        if echo "$TTY_DEV" | grep -q "://"; then
            MAVSDK_URL="$TTY_DEV"  # 已是完整 url (serial:///... tcp://...)
        else
            MAVSDK_URL="serial://${TTY_DEV}:${TTY_BAUD}"
        fi
    else
        MAVSDK_URL="serial:///dev/ttyS5:115200"  # 默认值, 事后可改配置
    fi
    sed -i "s|^mavsdk_url:.*|mavsdk_url: \"$MAVSDK_URL\"|" "$REAL_CONFIG"
    log "已写入 $REAL_CONFIG -> mavsdk_url: \"$MAVSDK_URL\""
fi

echo ""
echo "================================================================================"
echo "🎉 部署完成! 目录: $INSTALL_DIR"
echo ""
echo "启动命令:"
echo "  cd $INSTALL_DIR && ./dankong --config config/${ROBOT}-real-config.yaml"
echo "================================================================================"
