"""C11/2.2 Eyes+ material correction. Running this file only audits in memory."""
from copy import deepcopy
from itertools import product
from pathlib import Path
import json
import sys

HERE = Path(__file__).resolve().parent
TOOLS = HERE.parents[1] / "stock/tools/CustomModel"
FLAGS = {"_UseMask": "_USE_MASK", "_UseBlend": "_USE_BLEND"}


def configure_eye_plus(draw):
    """Disable the donor's optional mask and blend textures, retaining additive RGB."""
    if draw["material_name"] != "M_fx_endminf_toppotential_01":
        raise ValueError("Unexpected Eyes+ donor")
    state = draw["material_overrides"]
    if any(state["floats"].get(k) != 0 for k in FLAGS):
        raise ValueError("Eyes+ expects both auxiliary texture features off")
    disabled = state.setdefault("disable_keywords", [])
    for keyword in FLAGS.values():
        if keyword in state.get("enable_keywords", []):
            raise ValueError("Conflicting Eyes+ keyword " + keyword)
        if keyword not in disabled:
            disabled.append(keyword)


def audit():
    sys.path.insert(0, str(TOOLS))
    import bem_v1 as bem
    import bem_v11
    catalog = json.loads((TOOLS / "catalog/material-attributes.json").read_text(encoding="utf8"))
    assert set(FLAGS.values()) <= set(catalog["keywords"])
    for base in [HERE / "Cheyanne-2.0.2-c11", HERE.parent / "Cheyanne-2.2"]:
        source, payloads = bem.read_package(base / "models/Cheyanne.bem")
        m = deepcopy(source)
        iris, plus = m["meshes"][5]["draws"]
        assert m["textures"][plus["textures"][0]]["original_name"] == "T_fx_mask_309_C_M"
        assert plus["count"] == 432 and plus["material_component"] == 11
        configure_eye_plus(plus)
        configure_eye_plus(plus)
        assert plus["material_overrides"]["disable_keywords"] == list(FLAGS.values())
        bem.validate_manifest(m, len(payloads), payload_lengths=list(map(len, payloads)))
        groups = m["option_groups"]
        plans = 0
        for vals in product(*(g["choices"] for g in groups)):
            sel = {g["id"]:v["id"] for g,v in zip(groups, vals)}
            plan = bem_v11.selection_plan(m, sel)
            eyes = next(c for c in plan["components"] if c["target"] == 6)
            assert len(eyes["draws"]) == 2
            state = eyes["draws"][1]["material_overrides"]
            for enabled in product([False,True], repeat=2):
                inherited = {k for k,flag in zip(FLAGS.values(), enabled) if flag}
                inherited.difference_update(state["disable_keywords"])
                inherited.update(state.get("enable_keywords",[]))
                assert not inherited.intersection(FLAGS.values())
            assert [state["floats"][k] for k in ("_SrcBlend","_DstBlend","_ZWrite","_ZTest")] == [1,1,0,4]
            plans += 1
        del plus["material_overrides"]["disable_keywords"]
        assert source == m
        print(base.name,plans,"plans, only the two Eyes+ keyword overrides changed")


if __name__ == "__main__":
    audit()
