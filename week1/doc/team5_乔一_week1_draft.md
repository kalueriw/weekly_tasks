# Week1 实验报告

队伍：组5　姓名：乔一　日期：2026-12-02

## 1. 实验任务

| 序号 | 任务 | 交付物 |
|---|---|---|
| 1 | 安装 Windows 11 + Ubuntu 20.04 双系统，实现启动切换 | 双系统启动菜单截图、Ubuntu 桌面截图 |
| 2 | 在 Ubuntu 下安装 VSCode 并配置 C++ 环境 | C/C++ 插件截图、Hello World 运行截图 |
| 3 | 用 Markdown 撰写实验报告 | 本文档 |

## 2. 实现过程（含主要步骤与截图）

### 2.1 制作启动盘

从清华镜像站下载 `ubuntu-20.04.6-desktop-amd64.iso`，大小 4.05 GB。U 盘需要 8 GB 以上，写入过程会清空原有内容。

用 Win32 Disk Imager 写入：

1. 点击映像文件旁的文件夹图标，选择下载好的 `.iso`
2. 设备下拉框选择 U 盘所在盘符 `E:`
3. 点击"写入"，确认覆盖警告

文件对话框默认只显示 `*.img`。看不到 `.iso` 时把文件类型改为 `*.*`。

写盘完成后有三个现象：容量由 115.4 GB 变为 3.94 MB；只剩一个 `efi` 目录；弹出"需要格式化"提示。这些都正常，格式化提示点取消。

原因是 ISO 的字节流被直接写入 U 盘扇区，U 盘变成光盘结构。Windows 只识别其中的 EFI 小分区，容量显示因此变小。

### 2.2 查看磁盘分区类型

GPT 和 MBR 对应不同的分区方式，安装前需要确认。

`Win+X` → 磁盘管理 → 右键磁盘 → 属性 → 卷，查看"分区形式"，本机为 GPT。`Win+R` 输入 `msinfo32` 查看"BIOS 模式"，本机为 UEFI。

Secure Boot 保持开启。Ubuntu 的引导程序带微软签名，能通过固件校验。

### 2.3 预留空闲空间

磁盘管理 → 右键 C 盘 → 压缩卷，输入要压缩的空间量。

本次压缩 60 GB，C 盘由 499 GB 变为 439 GB。D 盘只剩 96.6 GB，压不出 60 GB，因此从 C 盘压缩。

压缩结果保持"未分配"，不新建分区，不格式化。

### 2.4 关闭快速启动与 BitLocker

安装前关闭这两项 Windows 设置，否则装完可能进不去系统。

快速启动：控制面板 → 电源选项 → 选择电源按钮的功能 → 更改当前不可用的设置 → 取消"启用快速启动" → 保存。开启时"关机"实际是半休眠，可能跳过 USB 检测，Windows 分区也处于未干净卸载状态。

BitLocker：设置 → 隐私和安全 → 设备加密。若已开启，先关闭并等待解密完成。开着加密装双系统，重启进 Windows 会索要 48 位恢复密钥。

### 2.5 从 U 盘启动

重启后从 U 盘引导，有两种方式。

开机按 `F2` 进 BIOS，把 U 盘调到启动顺序第一位，按 `F10` 保存退出。

或从"设置 → 系统 → 恢复 → 高级启动 → 使用设备"直接选择 U 盘，不进 BIOS。

U 盘同时出现两项时，选带 `UEFI:` 前缀的一项。不带前缀的是 Legacy 模式。

### 2.6 安装与手动分区

U 盘启动后选第一项进入安装程序。键盘布局选 Chinese，不勾选"安装 Ubuntu 时下载更新"，安装类型选"其他选项"。

分区方案：

| 挂载点 | 类型 | 大小 | 格式化 |
|---|---|---|---|
| `/boot/efi` | EFI 系统分区 | 500 MB | 是 |
| `swap` | 交换空间 | 10 GB | 是 |
| `/` | EXT4 | 剩余空间 | 是 |

EFI 分区从预留空间新建，格式化后挂载到 `/boot/efi`。Windows 原有的 ESP（`/dev/nvme0n1p1`）不修改，`EFI/Microsoft/Boot/bootmgfw.efi` 在它里面。

"安装启动引导器的设备"选新建的 EFI 分区编号，不要选 Windows 原有的 ESP。选错则装完不出现双系统选项。

点击"现在安装"，随后选择时区、设置用户名和密码。

### 2.7 重启与启动菜单

安装完成后点击重启，拔出 U 盘。重启出现 GRUB 菜单，共四项：`Ubuntu`、`Ubuntu 的高级选项`、`Windows Boot Manager (在 /dev/nvme0n1p1)`、`UEFI Firmware Settings`。

图 1　GRUB 双系统启动菜单

![GRUB 双系统启动菜单](images/01-grub.jpg)

菜单中同时有 Ubuntu 与 Windows Boot Manager，说明双系统安装成功。括号指向 Windows 原有的 ESP，Ubuntu 的引导程序在新建的 500 MB 分区上。

GRUB 菜单只显示数秒，此时系统尚未启动，只能用手机拍摄。

进入 Ubuntu 后的桌面：

图 2　Ubuntu 桌面

![Ubuntu 桌面](images/02-desktop.png)

系统时间比实际时间少 8 小时。Windows 把硬件时钟当本地时间，Ubuntu 默认当 UTC。执行以下命令修正：

```bash
timedatectl set-local-rtc 1 --adjust-system-clock
```

### 2.8 换源与安装常用工具

Ubuntu 默认软件源在国外，安装软件包速度慢。改为国内镜像站后速度提升。

```bash
sudo cp /etc/apt/sources.list /etc/apt/sources.list.bak

sudo sed -i 's@//.*archive.ubuntu.com@//mirrors.tuna.tsinghua.edu.cn@g' /etc/apt/sources.list
sudo sed -i 's@//.*security.ubuntu.com@//mirrors.tuna.tsinghua.edu.cn@g' /etc/apt/sources.list

sudo apt update
```

第一条命令备份原文件，两条 `sed` 把 `archive.ubuntu.com` 和 `security.ubuntu.com` 替换为清华镜像站，`apt update` 刷新索引。

图 3　换源后的 apt update

![换源后的 apt update](images/03-apt.png)

除第一行的 Microsoft 源外，其余索引均从 `mirrors.tuna.tsinghua.edu.cn` 获取，换源生效。

安装常用工具：

```bash
sudo apt install -y git vim curl wget build-essential
```

图 4　安装常用工具

![安装常用工具](images/04-install.png)

`build-essential` 提供 gcc、g++、make，是编译 C++ 的前提。截图中 `build-essential` 和 `git` 已是最新版，本次新增安装了 `curl`、`vim`、`vim-runtime`。

### 2.9 VSCode 与 C++ 环境

从官网下载 `.deb` 安装包，执行：

```bash
cd ~/Downloads
sudo apt install ./code_*.deb
```

用 `apt` 而不是 `dpkg`，安装时自动补齐依赖。

打开 VSCode，按 `Ctrl+Shift+X`，搜索 C++，安装 Microsoft 的 C/C++ 扩展（`ms-vscode.cpptools`）。

图 5　扩展面板中的 C/C++

![C/C++ 插件已安装](images/05-cpp.png)

新建目录和源文件：

```bash
mkdir -p ~/cpp/week1 && cd ~/cpp/week1
```

`hello.cpp`：

```cpp
#include <iostream>

int main() {
    std::cout << "hello world" << std::endl;
    return 0;
}
```

编译运行：

```bash
g++ hello.cpp -o hello && ./hello
```

在 VSCode 中打开该目录，按 `F5`，首次选 `C++ (GDB/LLDB)` → `g++ 生成和调试活动文件`。VSCode 生成 `.vscode/tasks.json` 和 `launch.json`，再按 `F5` 进入调试。

图 6　Hello World 运行结果

![Hello World 运行结果](images/06-hello.png)

终端输出 `hello world`，下一行 `[1] + Done /usr/bin/gdb --interpreter=mi ...` 说明程序由 gdb 启动，调试已生效。

### 2.10 Git 版本管理

```bash
sudo apt install -y git

git config --global user.name  "姓名"
git config --global user.email "邮箱"
git config --global init.defaultBranch main
```

在报告目录中初始化并提交：

```bash
cd ~/week1-report
git init

git add .
git commit -m "week1 submit"

git branch -M main
git remote add origin https://github.com/用户名/仓库名.git
git push -u origin main
```

顺序不能调换，缺少 `commit` 直接 `push` 会报 `src refspec main does not match any`。

GitHub 自 2021 年起不支持账号密码认证，`push` 时需要 Personal Access Token 或 SSH 密钥。

### 2.11 撰写报告

图片用相对路径引用：

```markdown
![GRUB 双系统启动菜单](images/01-grub.jpg)
```

`.md` 与 `images/` 放在同一层。图片文件名不使用空格和中文。

## 3. 遇到的问题与解决方法

| 现象 | 原因分析 | 尝试过程 | 解决方法 |
|---|---|---|---|
| 打开 ISO 后只有文件夹 | ISO 是光盘文件系统的快照，根目录以目录为主，系统本体在 `casper/filesystem.squashfs` | 核对 `casper`、`EFI`、`boot`、`pool` 四个目录 | 确认镜像完整；写盘工具中看不到 `.iso` 时把文件类型改为 `*.*` |
| 写盘后 U 盘只剩 3.94 MB 和一个 `efi` 目录，提示格式化 | U 盘被写成光盘结构，Windows 只识别 EFI 小分区 | 核对 `efi/boot/` 文件时间为 `2023-03-14`，与镜像构建日期一致 | 确认写盘成功，格式化提示点取消 |
| 不确定进引导要按哪个键 | 参考教程是华为电脑的 `F2`/`F12`，本机 BIOS 没有教程所述的 USB 开关 | 对照教程截图与实际界面 | 改用 Windows 高级启动的"使用设备"选择 U 盘 |

## 4. 总结与心得

### 4.1 模块理解

UEFI 固件不读 MBR 引导扇区，而是执行 GPT 磁盘上 ESP 分区里的 `.efi` 程序。Windows 的是 `EFI/Microsoft/Boot/bootmgfw.efi`，Ubuntu 的是 `EFI/ubuntu/grubx64.efi`。两者可以放在同一个 ESP，也可以各用一个。本次为 Ubuntu 新建了 500 MB 的 ESP。

GRUB 负责显示菜单并把控制权交给所选系统。Windows 菜单项由 `os-prober` 探测生成，`update-grub` 重写 `/boot/grub/grub.cfg`。

三个分区的分工：EFI 存放引导程序，与操作系统无关；swap 在内存不足时换出页面；`/` 是根文件系统，`/home`、`/etc`、`/usr` 都挂在它下面。

NTFS 是 Windows 的文件系统，ext4 是 Linux 的。Windows 默认无法读写 ext4，因此 Ubuntu 需要单独的分区。

`apt update` 更新软件包索引，`apt upgrade` 升级已安装的软件。索引指向的服务器由 `sources.list` 决定。

### 4.2 心得

装机的风险集中在安装之前：快速启动是否关闭、BitLocker 是否解密、EFI 分区是否被误格式化。这三件与安装过程无关，但任一件出错，后果都比装不上严重。

教程有环境依赖。参考链接的 BIOS 操作是华为界面，本机 BIOS 没有对应选项。照抄步骤而不清楚这一步的作用，换一台机器就会卡住。

判断结果要先确认标准。写盘后 U 盘容量从 115.4 GB 变成 3.94 MB 并提示格式化，看似失败，实际是成功。打开 ISO 只有文件夹，看似残缺，实际是光盘镜像的本来结构。

## 附录　截图清单

| 编号 | 位置 | 文件名 | 内容 | 状态 |
|---|---|---|---|---|
| 1 | 2.7 | `01-grub.jpg` | GRUB 启动菜单（手机拍摄） | 已有 |
| 2 | 2.7 | `02-desktop.png` | Ubuntu 20.04 桌面 | 已有 |
| 3 | 2.8 | `03-apt.png` | 换源后的 apt update | 已有 |
| 4 | 2.8 | `04-install.png` | 安装常用工具 | 已有 |
| 5 | 2.9 | `05-cpp.png` | C/C++ 扩展已安装 | 已有 |
| 6 | 2.9 | `06-hello.png` | Hello World 运行结果 | 已有 |

截图存放在与 `.md` 同级的 `images/` 目录。
