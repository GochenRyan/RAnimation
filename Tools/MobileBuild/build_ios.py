#!/usr/bin/env python3
"""
Zero-Mac-Git SSH remote iOS build & deploy driver for SkeletalAnimMobile.

Runs on the Windows development PC:
  1. (Optional) Runs MobileAssetCooker on Windows to refresh _MobileBundle/
  2. Streams only the minimal iOS subset (Packages on first run / --sync-packages;
     CMake + SkeletalAnimMobile + MobileAssetFormat + TrsTexture + MobileBundle every run)
     over SSH into ~/RAnimationMobileBuild on Mac mini M4
  3. Remotely auto-detects MoltenVK.xcframework, connected iPhone UDID, and Team ID
  4. Generates .xcodeproj via CMake (-G Xcode -DCMAKE_SYSTEM_NAME=iOS), builds & signs via xcodebuild
  5. Installs & launches on iPhone via xcrun devicectl (streaming console logs back to Windows)

Usage:
  python Tools/MobileBuild/build_ios.py --host user@mac-mini.local --sync-packages
  python Tools/MobileBuild/build_ios.py --thin-bundle --skip-cook
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import re
import shlex
import socket
import subprocess
import sys

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
CONFIG_LOCAL = pathlib.Path(__file__).resolve().parent / "mobile_remote.local.json"
CONFIG_EXAMPLE = pathlib.Path(__file__).resolve().parent / "mobile_remote.example.json"

IOS_PACKAGES = [
    "Packages/SDL",
    "Packages/NRI",
    "Packages/Mathlib",
    "Packages/JoltPhysics",
    "Packages/imgui",
    "Packages/fmt",
    "Packages/glm",
    "Packages/detex",
]

CORE_SYNC_PATHS = [
    "CMakeLists.txt",
    "CMake/OutputDirectories.cmake",
    "CMake/sdl_options.cmake",
    "CMake/imgui_options.cmake",
    "CMake/jolt_options.cmake",
    "CMake/Release/fmt_release.cmake",
    "CMake/Release/detex_release.cmake",
    "Tools/TrsTexture",
    "Tools/MobileAssetFormat",
    "Samples/SkeletalAnimMobile",
]


def detect_pc_lan_ip(target_host: str = "") -> str:
    # Prefer routing toward the Mac mini's LAN IP so Clash/VPN TUN adapters (e.g. 198.18.0.1) are bypassed.
    probe_host = target_host.split("@")[-1] if "@" in target_host else target_host
    for dest in [probe_host, "192.168.0.1", "8.8.8.8"]:
        if not dest:
            continue
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect((dest, 80))
                ip = s.getsockname()[0]
                if not ip.startswith("198.18.") and not ip.startswith("127."):
                    return ip
        except Exception:
            continue
    return "127.0.0.1"


def read_keychain_password(cfg: dict) -> str:
    val = os.environ.get("RANIM_MAC_KEYCHAIN_PASS") or cfg.get("keychainPassword", "")
    if val:
        return val
    if sys.platform == "win32":
        import winreg
        for hive, subkey in [
            (winreg.HKEY_CURRENT_USER, "Environment"),
            (winreg.HKEY_LOCAL_MACHINE, r"SYSTEM\CurrentControlSet\Control\Session Manager\Environment"),
        ]:
            try:
                with winreg.OpenKey(hive, subkey) as k:
                    reg_val, _ = winreg.QueryValueEx(k, "RANIM_MAC_KEYCHAIN_PASS")
                    if reg_val:
                        return str(reg_val)
            except OSError:
                continue
    return ""


def load_config() -> dict:
    path = CONFIG_LOCAL if CONFIG_LOCAL.is_file() else CONFIG_EXAMPLE
    if path.is_file():
        return json.loads(path.read_text(encoding="utf-8"))
    return {}


def quote_remote_path(path_str: str) -> str:
    """Shell-quote a POSIX path while preserving leading '~/' home expansion."""
    if path_str == "~":
        return '"$HOME"'
    if path_str.startswith("~/"):
        return '"$HOME"/' + shlex.quote(path_str[2:])
    return shlex.quote(path_str)


def ssh_run(
    host: str,
    remote_cmd: str,
    capture: bool = False,
    check: bool = True,
    stdin_text: str | None = None,
) -> subprocess.CompletedProcess:
    full_cmd = f'export PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"; {remote_cmd}'
    cmd = ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=accept-new", host, full_cmd]
    kwargs: dict = {}
    if stdin_text is not None:
        kwargs["input"] = stdin_text
        kwargs["text"] = True
    if capture:
        res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, **kwargs)
    else:
        res = subprocess.run(cmd, **kwargs)
    if check and res.returncode != 0:
        if capture:
            sys.stderr.write(res.stdout)
            sys.stderr.write(res.stderr)
        safe_cmd = re.sub(r"(unlock-keychain\s+-p\s+)\S+", r"\1<redacted>", remote_cmd)
        raise RuntimeError(f"SSH command failed (exit {res.returncode}): {safe_cmd}")
    return res


def sync_paths_via_tar(host: str, remote_dir: str, rel_paths: list[str], excludes: list[str] | None = None):
    existing = [p for p in rel_paths if (REPO_ROOT / p).exists()]
    if not existing:
        return
    print(f"[SYNC] Streaming {len(existing)} path(s) -> {host}:{remote_dir} ...", flush=True)
    tar_cmd = ["tar", "-cf", "-"]
    for ex in (excludes or []):
        tar_cmd += ["--exclude", ex]
    tar_cmd += existing

    q_remote_dir = quote_remote_path(remote_dir)
    ssh_cmd = [
        "ssh",
        "-o",
        "BatchMode=yes",
        "-o",
        "StrictHostKeyChecking=accept-new",
        host,
        f"mkdir -p {q_remote_dir} && tar -xf - -C {q_remote_dir}",
    ]

    p_tar = subprocess.Popen(tar_cmd, cwd=str(REPO_ROOT), stdout=subprocess.PIPE)
    p_ssh = subprocess.Popen(ssh_cmd, stdin=p_tar.stdout)
    assert p_tar.stdout is not None
    p_tar.stdout.close()
    rc_ssh = p_ssh.wait()
    rc_tar = p_tar.wait()
    if rc_tar != 0 or rc_ssh != 0:
        raise RuntimeError(f"tar|ssh sync failed (tar={rc_tar}, ssh={rc_ssh})")


def sync_bundle(host: str, remote_dir: str, thin_bundle: bool):
    bundle_dir = REPO_ROOT / "_MobileBundle"
    if not bundle_dir.is_dir():
        raise RuntimeError("_MobileBundle/ not found. Run MobileAssetCooker first (or omit --skip-cook).")
    if thin_bundle:
        paths = ["_MobileBundle/manifest.json", "_MobileBundle/shaders"]
        print("[SYNC] Thin-bundle mode: syncing manifest.json + shaders/ only.", flush=True)
        sync_paths_via_tar(host, remote_dir, paths)
    else:
        print("[SYNC] Full offline bundle mode: syncing _MobileBundle/.", flush=True)
        sync_paths_via_tar(
            host,
            remote_dir,
            ["_MobileBundle"],
            excludes=["_MobileBundle/_Cache", "_MobileBundle/_UserData"],
        )


def patch_remote_nri_for_ios(host: str, remote_dir: str):
    """Patch only the Mac staging copy of Packages/NRI for direct iOS MoltenVK.framework usage:
      1. SharedExternal.h: load @rpath/MoltenVK.framework/MoltenVK instead of libvulkan.1.dylib on iOS
      2. Creation.cpp & DeviceVK.hpp: do not require VK_KHR_portability_enumeration when talking directly
         to MoltenVK ICD without the Khronos Vulkan Loader (only enable it if supported).
    Keeps the local Packages/NRI git submodule 100% untouched. Idempotent (preserves mtime if already patched).
    """
    py = f"""
import pathlib

root = (pathlib.Path({json.dumps(remote_dir)}).expanduser() / 'Packages/NRI/Source')

def patch(rel, marker, old, new):
    p = root / rel
    txt = p.read_text(encoding='utf-8').replace('\\r\\n', '\\n')
    if marker in txt:
        return
    assert old in txt, f'Pattern not found in {{p}}'
    p.write_text(txt.replace(old, new, 1), encoding='utf-8')
    print(f'[PATCH] Updated remote staging Packages/NRI/Source/{{rel}} for iOS MoltenVK')

patch(
    'Shared/SharedExternal.h',
    '@rpath/MoltenVK.framework/MoltenVK',
    '#elif defined(__APPLE__)\\n#    define NRI_VULKAN_LOADER_NAME "libvulkan.1.dylib" // TODO: libvulkan.dylib?',
    '#elif defined(__APPLE__)\\n#    include <TargetConditionals.h>\\n#    if defined(TARGET_OS_IPHONE) && TARGET_OS_IPHONE\\n#        define NRI_VULKAN_LOADER_NAME "@rpath/MoltenVK.framework/MoltenVK"\\n#    else\\n#        define NRI_VULKAN_LOADER_NAME "libvulkan.1.dylib" // TODO: libvulkan.dylib?\\n#    endif',
)

patch(
    'Creation/Creation.cpp',
    'RANIM_IOS_DIRECT_MOLTENVK',
    '#    ifdef __APPLE__\\n    std::array<const char*, 2> instanceExtensions = {{"VK_KHR_get_physical_device_properties2", VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME}};\\n\\n    instanceCreateInfo.enabledExtensionCount = (uint32_t)instanceExtensions.size();\\n    instanceCreateInfo.ppEnabledExtensionNames = instanceExtensions.data();\\n    instanceCreateInfo.flags = VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;\\n#    endif',
    '#    ifdef __APPLE__\\n    // RANIM_IOS_DIRECT_MOLTENVK: direct MoltenVK ICD on iOS does not expose loader-only VK_KHR_portability_enumeration.\\n#        if defined(TARGET_OS_IPHONE) && TARGET_OS_IPHONE\\n    std::array<const char*, 1> instanceExtensions = {{"VK_KHR_get_physical_device_properties2"}};\\n    instanceCreateInfo.enabledExtensionCount = (uint32_t)instanceExtensions.size();\\n    instanceCreateInfo.ppEnabledExtensionNames = instanceExtensions.data();\\n#        else\\n    std::array<const char*, 2> instanceExtensions = {{"VK_KHR_get_physical_device_properties2", VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME}};\\n    instanceCreateInfo.enabledExtensionCount = (uint32_t)instanceExtensions.size();\\n    instanceCreateInfo.ppEnabledExtensionNames = instanceExtensions.data();\\n    instanceCreateInfo.flags = VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;\\n#        endif\\n#    endif',
)

patch(
    'VK/DeviceVK.hpp',
    'RANIM_IOS_PORTABILITY_GUARD_1',
    '#ifdef __APPLE__\\n    // Mandatory\\n    desiredInstanceExts.push_back(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME);\\n    desiredInstanceExts.push_back(VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME);\\n#endif',
    '#ifdef __APPLE__\\n    // RANIM_IOS_PORTABILITY_GUARD_1: only enable portability enumeration when advertised (Vulkan Loader vs direct MoltenVK).\\n    if (IsExtensionSupported(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME, supportedExts))\\n        desiredInstanceExts.push_back(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME);\\n    desiredInstanceExts.push_back(VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME);\\n#endif',
)

patch(
    'VK/DeviceVK.hpp',
    'RANIM_IOS_PORTABILITY_GUARD_2',
    '#ifdef __APPLE__\\n    instanceCreateInfo.flags = (VkInstanceCreateFlags)VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR,\\n#endif',
    '#ifdef __APPLE__\\n    // RANIM_IOS_PORTABILITY_GUARD_2\\n    if (IsExtensionSupported(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME, desiredInstanceExts))\\n        instanceCreateInfo.flags = (VkInstanceCreateFlags)VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;\\n#endif',
)
"""
    cmd = ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=accept-new", host, "python3 -"]
    res = subprocess.run(cmd, input=py, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"Remote NRI iOS patch failed (exit {res.returncode})")


def detect_remote_env(host: str, cfg: dict) -> tuple[str, str, str]:
    molten = cfg.get("moltenVkPath", "")
    team_id = cfg.get("teamId", "")
    device_id = cfg.get("deviceId", "")

    probe = ssh_run(
        host,
        "find ~/VulkanSDK -name MoltenVK.xcframework 2>/dev/null | grep '/iOS/' | head -n 1; "
        "echo '---TEAM---'; "
        "security find-identity -v -p codesigning 2>/dev/null | grep 'Apple Development' | head -n 1; "
        "echo '---DEV---'; "
        "xcrun devicectl list devices 2>/dev/null | grep -i 'connected' | head -n 1",
        capture=True,
    ).stdout

    parts = probe.split("---TEAM---")
    if not molten and parts:
        molten = parts[0].strip()
    if len(parts) > 1:
        sub = parts[1].split("---DEV---")
        if not team_id and sub:
            m = re.search(r"\(([A-Z0-9]{10})\)", sub[0])
            if m:
                team_id = m.group(1)
        if not device_id and len(sub) > 1:
            m = re.search(r"([0-9A-Fa-f]{8}-[0-9A-Fa-f]{16})", sub[1])
            if m:
                device_id = m.group(1)

    print(f"[MAC] MoltenVK : {molten or '(NOT FOUND)'}")
    print(f"[MAC] Team ID  : {team_id or '(NOT FOUND)'}")
    print(f"[MAC] Device   : {device_id or '(NOT CONNECTED)'}", flush=True)
    return molten, team_id, device_id


def main():
    cfg = load_config()
    parser = argparse.ArgumentParser(description="Build & deploy SkeletalAnimMobile to iPhone via SSH -> Mac mini")
    parser.add_argument("--host", default=cfg.get("host") or cfg.get("macHost", "user@mac-mini.local"))
    parser.add_argument("--remote-dir", default=cfg.get("remoteDir", "~/RAnimationMobileBuild"))
    parser.add_argument("--bundle-id", default=cfg.get("bundleId", "com.ranimation.skeletalanimmobile"))
    parser.add_argument("--config", default="Release", choices=["Debug", "Release"])
    parser.add_argument("--sync-packages", action="store_true", help="Sync Packages/ submodules to Mac (auto on first run)")
    parser.add_argument("--skip-cook", action="store_true", help="Skip running Windows MobileAssetCooker")
    parser.add_argument("--thin-bundle", action="store_true", help="Embed shaders + manifest only; stream assets via File Server")
    parser.add_argument("--file-server", default="", help="Override default PC File Server URL embedded in App")
    parser.add_argument("--no-launch", action="store_true", help="Build & install only; do not launch with console")
    parser.add_argument("--build-only", action="store_true", help="Configure & build .app only; skip install/launch")
    parser.add_argument("--unsigned", action="store_true", help="Pass CODE_SIGNING_ALLOWED=NO (verify compile/link over SSH without keychain unlock)")
    args = parser.parse_args()

    # 1. Optional Windows cook
    if not args.skip_cook:
        cooker = REPO_ROOT / "_Bin" / args.config / "MobileAssetCooker.exe"
        if not cooker.is_file():
            cooker = REPO_ROOT / "_Bin" / "Release" / "MobileAssetCooker.exe"
        if cooker.is_file():
            print(f"[COOK] Running {cooker} ...", flush=True)
            subprocess.run([str(cooker), "--repo", str(REPO_ROOT), "--out", str(REPO_ROOT / "_MobileBundle")], check=True)
        else:
            print("[COOK] MobileAssetCooker.exe not found; using existing _MobileBundle/", flush=True)

    # 2. Check whether remote Packages/ already exists
    need_packages = args.sync_packages
    if not need_packages:
        q_remote = quote_remote_path(args.remote_dir)
        chk = ssh_run(args.host, f"test -d {q_remote}/Packages/SDL && test -d {q_remote}/Packages/NRI", check=False)
        if chk.returncode != 0:
            need_packages = True

    if need_packages:
        sync_paths_via_tar(
            args.host,
            args.remote_dir,
            IOS_PACKAGES,
            excludes=[".git", "*.pdb", "*.obj", "*.o", "build", "_Bin", "Test", "Samples", "UnitTests"],
        )

    sync_paths_via_tar(args.host, args.remote_dir, CORE_SYNC_PATHS, excludes=["*.user", ".DS_Store"])
    sync_bundle(args.host, args.remote_dir, args.thin_bundle)
    patch_remote_nri_for_ios(args.host, args.remote_dir)

    # 3. Auto-detect Mac SDK / Team / iPhone UDID
    molten, team_id, device_id = detect_remote_env(args.host, cfg)
    if not molten:
        raise RuntimeError("Could not locate iOS MoltenVK.xcframework on Mac mini.")

    pc_ip = detect_pc_lan_ip(args.host)
    port = cfg.get("fileServerPort", 8765)
    file_server_url = args.file_server or f"http://{pc_ip}:{port}"
    print(f"[CFG] Default PC File Server URL: {file_server_url}", flush=True)

    prov_profile = cfg.get("provisioningProfile", "")

    # Derive VulkanSDK iOS headers & MoltenVK binary so Packages/NRI's find_package(Vulkan REQUIRED)
    # resolves cleanly to the iOS SDK instead of searching host macOS paths.
    vulkan_ios_root = str(pathlib.PurePosixPath(molten).parent.parent)
    vulkan_inc = f"{vulkan_ios_root}/include"
    vulkan_lib = f"{molten}/ios-arm64/MoltenVK.framework/MoltenVK"

    # 4. Remote CMake Xcode generation + xcodebuild
    q_remote_dir = quote_remote_path(args.remote_dir)
    cmake_cmd = (
        f"cd {q_remote_dir} && "
        f"cmake -S . -B build-ios -G Xcode "
        f"-DCMAKE_SYSTEM_NAME=iOS "
        f"-DCMAKE_OSX_ARCHITECTURES=arm64 "
        f"-DCMAKE_OSX_DEPLOYMENT_TARGET=16.0 "
        f"-DVulkan_INCLUDE_DIR={shlex.quote(vulkan_inc)} "
        f"-DVulkan_LIBRARY={shlex.quote(vulkan_lib)} "
        f"-DRANIM_MOLTENVK_XCFRAMEWORK={shlex.quote(molten)} "
        f"-DRANIM_IOS_BUNDLE_ID={shlex.quote(args.bundle_id)} "
        f"-DRANIM_IOS_TEAM_ID={shlex.quote(team_id)} "
        f"-DRANIM_IOS_PROVISIONING_PROFILE={shlex.quote(prov_profile)} "
        f"-DRANIM_DEFAULT_FILE_SERVER_URL={shlex.quote(file_server_url)} "
        f"-DRANIM_IOS_MOBILE_BUNDLE_PATH=\"$PWD/_MobileBundle\""
    )
    print("[CMAKE] Generating iOS .xcodeproj on Mac mini ...", flush=True)
    ssh_run(args.host, cmake_cmd)

    dest = "generic/platform=iOS" if args.unsigned else (f"id={device_id}" if device_id else "generic/platform=iOS")
    prov_flag = "" if (prov_profile or args.unsigned) else "-allowProvisioningUpdates "
    sign_flags = "CODE_SIGNING_ALLOWED=NO CODE_SIGNING_REQUIRED=NO " if args.unsigned else ""
    keychain_path = cfg.get("keychainPath", "~/Library/Keychains/login.keychain-db")
    keychain_pass = read_keychain_password(cfg)
    unlock_prefix = ""
    stdin_payload = None
    if keychain_pass and not args.unsigned:
        # Feed keychain password via SSH stdin (never appears in local/remote argv or exception logs).
        unlock_prefix = f'IFS= read -r _kp && security unlock-keychain -p "$_kp" {quote_remote_path(keychain_path)} && unset _kp && '
        stdin_payload = keychain_pass + "\n"
    xcode_cmd = (
        f"cd {q_remote_dir} && "
        f"{unlock_prefix}"
        f"xcodebuild -project build-ios/RAnimation.xcodeproj "
        f"-scheme SkeletalAnimMobile "
        f"-configuration {shlex.quote(args.config)} "
        f"-destination {shlex.quote(dest)} "
        f"{prov_flag}{sign_flags}build"
    )
    print(f"[XCODE] Building & signing SkeletalAnimMobile ({args.config}, dest={dest}) ...", flush=True)
    ssh_run(args.host, xcode_cmd, stdin_text=stdin_payload)

    if args.build_only:
        print("[DONE] Build succeeded (--build-only).")
        return

    if not device_id:
        raise RuntimeError("No connected iPhone detected by xcrun devicectl; cannot install.")

    app_path = f"{args.remote_dir}/build-ios/Samples/SkeletalAnimMobile/{args.config}-iphoneos/SkeletalAnimMobile.app"
    print(f"[INSTALL] Installing {app_path} to iPhone ({device_id}) ...", flush=True)
    ssh_run(args.host, f"xcrun devicectl device install app --device {shlex.quote(device_id)} {quote_remote_path(app_path)}")

    if not args.no_launch:
        print(f"[LAUNCH] Starting {args.bundle_id} with live console (Ctrl+C to detach) ...", flush=True)
        ssh_run(
            args.host,
            f"xcrun devicectl device process launch --device {shlex.quote(device_id)} --console --terminate-existing {shlex.quote(args.bundle_id)}",
            check=False,
        )


if __name__ == "__main__":
    main()
