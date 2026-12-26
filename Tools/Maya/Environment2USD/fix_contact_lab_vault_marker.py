"""Move |IKMarkers|Station11_Vault in Contact_Lab.ma to exact Vault_cap top center (0, 83, -657) cm."""
import maya.standalone
maya.standalone.initialize(name="python")
import maya.cmds as cmds

SCENE = r"S:\Github\SourceArt_RA\environments\scenes\01_Contact_Lab\Contact_Lab.ma"
cmds.file(SCENE, open=True, force=True)

node = "|IKMarkers|Station11_Vault"
if not cmds.objExists(node):
    raise RuntimeError(f"Missing {node}")

old_t = cmds.getAttr(node + ".translate")[0]
cmds.setAttr(node + ".translate", 0.0, 83.0, -657.0, type="double3")
new_t = cmds.getAttr(node + ".translate")[0]
print(f"[Station11_Vault] moved {old_t} -> {new_t} cm")

cmds.file(save=True, force=True)
print("[Station11_Vault] saved Contact_Lab.ma")
maya.standalone.uninitialize()
