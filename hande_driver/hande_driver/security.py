"""SROS2 が効いていなければ起動しない（ROS に依存しない。単体で試せる）。

inou-robot-studio-ros2 の inou_arm_supervisor/keystore.py の launch_security_problem と同じ考え：
ROS_SECURITY_ENABLE=true・Enforce・鍵束に enclave /hande_driver があり、その署名と governance を
permissions CA で確かめる。ノードは /hande_driver の enclave で動いていなければならない。

どの enclave が ~/grip などを呼べるかの権限（監督ノードだけに開く）は、inou-robot-studio-ros2 の security/ にある。

唯一の抜け道は ``unsecured_for_fake_only``：テストと偽の Hand-E のためだけで、この PC の中（ループバック）の相手しか
受けない。ループバックの先を腕へ転送していれば見分けられないので、転送と一緒に使わない。
"""

from __future__ import annotations

import ipaddress
import os
import subprocess
from collections.abc import Mapping, Sequence
from xml.etree import ElementTree

ENCLAVE = "/hande_driver"
ENCLAVE_FILES = ("cert.pem", "key.pem", "governance.p7s", "permissions.p7s",
                 "identity_ca.cert.pem", "permissions_ca.cert.pem")


def _covers(rule: ElementTree.Element, domain_id: int) -> bool:
    domains = rule.find("domains")
    if domains is None:
        return False
    for item in domains:
        try:
            if item.tag == "id" and int((item.text or "").strip()) == domain_id:
                return True
            if item.tag == "id_range":
                low = int((item.findtext("min") or "").strip())
                high_text = (item.findtext("max") or "").strip()
                if low <= domain_id and (not high_text or domain_id <= int(high_text)):
                    return True
        except ValueError:
            continue
    return False


def governance_problem(governance_xml: str, domain_id: int = 0) -> str | None:
    """domain_id の最初の domain_rule が、鍵の無い参加者を入れず、参加とすべてのトピックの書き込みに
    アクセス制御をかけ、メッセージを署名か暗号化しているか。かけていなければ理由。"""
    try:
        root = ElementTree.fromstring(governance_xml[governance_xml.index("<"):])
    except (ValueError, ElementTree.ParseError):
        return "the governance cannot be read"
    rule = next((r for r in root.iter("domain_rule") if _covers(r, domain_id)), None)
    if rule is None:
        return f"no governance rule covers domain {domain_id}"
    if (rule.findtext("allow_unauthenticated_participants") or "").strip().lower() != "false":
        return "the governance lets unauthenticated participants in"
    if (rule.findtext("enable_join_access_control") or "").strip().lower() != "true":
        return "the governance does not control joining"
    if (rule.findtext("rtps_protection_kind") or "").strip().upper() in ("", "NONE"):
        return "the governance does not protect the messages (rtps_protection_kind)"
    topic_rules = rule.findall("topic_access_rules/topic_rule")
    if not topic_rules:
        return "the governance has no topic rules"
    for topic_rule in topic_rules:
        if (topic_rule.findtext("enable_write_access_control") or "").strip().lower() != "true":
            expression = (topic_rule.findtext("topic_expression") or "").strip()
            return f"the governance does not control writing to {expression!r}"
    if not any((r.findtext("topic_expression") or "").strip() == "*" for r in topic_rules):
        return "the governance has no rule for every topic ('*')"
    return None


def enclave_of(env: Mapping[str, str], argv: Sequence[str]) -> str:
    """このプロセスが使う enclave：ROS_SECURITY_ENCLAVE_OVERRIDE が先、無ければ --ros-args の --enclave/-e。"""
    override = env.get("ROS_SECURITY_ENCLAVE_OVERRIDE", "")
    if override:
        return override
    args = list(argv)
    in_ros_args = False
    for i, arg in enumerate(args):
        if arg == "--ros-args":
            in_ros_args = True
        elif arg == "--":
            in_ros_args = False
        elif in_ros_args and arg in ("--enclave", "-e") and i + 1 < len(args):
            return args[i + 1]
    return ""


def _verify(path: str, ca: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(["openssl", "smime", "-verify", "-text", "-in", path, "-CAfile", ca],
                          capture_output=True, text=True, check=False)


def security_problem(env: Mapping[str, str], argv: Sequence[str]) -> str | None:
    """SROS2 が Enforce で、/hande_driver の enclave で動いていて、その鍵が確かめられるか。無ければ理由。"""
    if env.get("ROS_SECURITY_ENABLE", "") != "true":  # rcl は "true" と完全に一致するときだけ有効にする
        return "ROS_SECURITY_ENABLE is not exactly 'true' (rcl enables security only for that)"
    if env.get("ROS_SECURITY_STRATEGY") != "Enforce":
        return "ROS_SECURITY_STRATEGY is not Enforce"
    keystore = env.get("ROS_SECURITY_KEYSTORE", "")
    if not keystore:
        return "ROS_SECURITY_KEYSTORE is not set"
    enclave = enclave_of(env, argv)
    if enclave != ENCLAVE:
        return (f"the driver runs in enclave {enclave or '(none)'!r}, not {ENCLAVE}: set "
                f"ROS_SECURITY_ENCLAVE_OVERRIDE={ENCLAVE} or --ros-args --enclave {ENCLAVE}")
    directory = os.path.join(keystore, "enclaves", ENCLAVE.lstrip("/"))
    for name in ENCLAVE_FILES:
        if not os.path.isfile(os.path.join(directory, name)):
            return f"no {name} for enclave {ENCLAVE} in ROS_SECURITY_KEYSTORE={keystore!r}"
    ca = os.path.join(directory, "permissions_ca.cert.pem")
    if _verify(os.path.join(directory, "permissions.p7s"), ca).returncode != 0:
        return f"the permissions of enclave {ENCLAVE} in {keystore!r} do not verify against its permissions CA"
    governance = _verify(os.path.join(directory, "governance.p7s"), ca)
    if governance.returncode != 0:
        return f"the governance of enclave {ENCLAVE} in {keystore!r} does not verify against its permissions CA"
    problem = governance_problem(governance.stdout, int(env.get("ROS_DOMAIN_ID") or 0))
    if problem:
        return f"{problem} (enclave {ENCLAVE}, {keystore!r}): permissions would not hold"
    return None


def unsecured_problem(host: str) -> str | None:
    """unsecured_for_fake_only を受けるのは、この PC の中の偽物のときだけ。"""
    try:
        if ipaddress.ip_address(host).is_loopback:
            return None
    except ValueError:
        pass
    return (f"unsecured_for_fake_only is for the fake Hand-E on this computer only, and {host!r} is not a loopback "
            "address: never run unsecured against a real gripper")
