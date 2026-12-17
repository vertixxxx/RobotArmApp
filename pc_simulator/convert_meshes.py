"""Converteste mesh-urile .dae ale myCobot 320 in .obj simplificate si genereaza un URDF usor pentru PyBullet.

- PyBullet incarca greu (sau deloc) fisierele Collada mari: unele au >200k triunghiuri,
  iar gripper-ul nu poate fi citit deloc de PyBullet.
- Aici le citim cu trimesh, le scalam din mm in metri, le simplificam si le salvam ca OBJ.
- In URDF-ul generat folosim pentru <collision> invelitori convexe simple (_col.obj)
  si adaugam o culoare pentru fiecare piesa.

Rulare manuala:  python convert_meshes.py   (sau automat din sim_server.py)
"""
import os
import re

URDF_FOLDER = "mycobot_320_m5_2022"
SOURCE_URDF = os.path.join(URDF_FOLDER, "new_mycobot_pro_320_m5_2022_gripper.urdf")
OUTPUT_URDF = os.path.join(URDF_FOLDER, "sim_ready_320_gripper.urdf")
OBJ_FOLDER = os.path.join(URDF_FOLDER, "meshes_obj")

# Numar maxim de triunghiuri pastrate per piesa (suficient de detaliat, dar usor pentru GPU)
MAX_FACES = {"base": 12000, "gripper_base": 12000}
DEFAULT_MAX_FACES = 8000

ARM_COLOR = "0.92 0.92 0.92 1"
GRIPPER_COLOR = "0.25 0.25 0.25 1"


COLLISION_FACES = 150  # Forma de coliziune = invelitoare convexa foarte simpla (rapid de verificat)


def convert_mesh(dae_path, obj_path, max_faces, col_path=None):
    import trimesh

    scene = trimesh.load(dae_path, force="scene")
    mesh = scene.to_geometry() if hasattr(scene, "to_geometry") else scene.dump(concatenate=True)
    mesh = trimesh.Trimesh(vertices=mesh.vertices * 0.001, faces=mesh.faces, process=True)  # mm -> m
    original = len(mesh.faces)
    if col_path:
        hull = mesh.convex_hull
        if len(hull.faces) > COLLISION_FACES:
            hull = hull.simplify_quadric_decimation(face_count=COLLISION_FACES)
        hull.export(col_path, file_type="obj")
    if original > max_faces:
        mesh = mesh.simplify_quadric_decimation(face_count=max_faces)
    mesh.export(obj_path, file_type="obj", include_normals=True)
    print(f"  {os.path.basename(dae_path):20s} {original:7d} -> {len(mesh.faces):6d} triunghiuri")


def outputs_ready():
    return os.path.exists(OUTPUT_URDF) and os.path.isdir(OBJ_FOLDER) and \
        os.path.getmtime(OUTPUT_URDF) >= os.path.getmtime(__file__)


def prepare_robot(force=False):
    """Returneaza calea catre URDF-ul usor, generandu-l doar daca lipseste."""
    if not force and outputs_ready():
        return OUTPUT_URDF

    print("Convertesc mesh-urile 3D (doar prima data, ~10-20 secunde)...")
    os.makedirs(OBJ_FOLDER, exist_ok=True)

    with open(SOURCE_URDF, "r", encoding="utf-8") as f:
        urdf = f.read()

    # 1. Coliziuni: foloseste invelitori convexe simple (<nume>_col.obj) in loc de mesh-urile grele.
    #    Sunt necesare pentru detectia self-collision.
    def replace_collision(block):
        return re.sub(r'<mesh filename="[^"]*?([^/"]+)\.dae"\s*/>',
                      lambda m: f'<mesh filename="meshes_obj/{m.group(1)}_col.obj"/>', block.group(0))

    urdf = re.sub(r"<collision>.*?</collision>", replace_collision, urdf, flags=re.S)

    # 2. Converteste fiecare mesh vizual si inlocuieste calea package://... cu OBJ-ul local
    def replace_mesh(match):
        name = os.path.splitext(os.path.basename(match.group(1)))[0]
        dae_path = os.path.join(URDF_FOLDER, name + ".dae")
        obj_path = os.path.join(OBJ_FOLDER, name + ".obj")
        col_path = os.path.join(OBJ_FOLDER, name + "_col.obj")
        if force or not (os.path.exists(obj_path) and os.path.exists(col_path)):
            convert_mesh(dae_path, obj_path, MAX_FACES.get(name, DEFAULT_MAX_FACES), col_path)
        color = GRIPPER_COLOR if name.startswith("gripper") else ARM_COLOR
        return (f'<mesh filename="meshes_obj/{name}.obj"/>'
                f'</geometry><material name="{name}_mat"><color rgba="{color}"/></material><geometry_end/>')

    urdf = re.sub(r'<mesh filename="([^"]+\.dae)"\s*/>', replace_mesh, urdf)
    # Muta <material> in afara lui <geometry> (cerinta URDF)
    urdf = re.sub(r"</geometry>(<material.*?</material>)<geometry_end/>\s*</geometry>", r"</geometry>\1", urdf, flags=re.S)

    with open(OUTPUT_URDF, "w", encoding="utf-8") as f:
        f.write(urdf)
    print(f"URDF generat: {OUTPUT_URDF}")
    return OUTPUT_URDF


if __name__ == "__main__":
    prepare_robot(force=True)
