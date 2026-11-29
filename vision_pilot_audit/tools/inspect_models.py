#!/usr/bin/env python3
# ruff: noqa: E501  (audit data tables and file paths)
"""Static inspection of the Vision Pilot ONNX files (no inference): I/O, opset, producer, metadata, op counts,
external data, and the operators that produce each output. Writes reports/model_inspection.json.

    python inspect_models.py <vision_pilot>/VisionPilot/modules/models/weights vision_pilot_audit/reports/model_inspection.json
"""

from __future__ import annotations

import collections
import glob
import hashlib
import json
import os
import sys

import onnx
from onnx import numpy_helper


def _sha256(path: str) -> str:
    with open(path, "rb") as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def output_subgraph(graph, name, depth=3):
    prod = {o: n for n in graph.node for o in n.output}

    def rec(t, d):
        n = prod.get(t)
        if n is None:
            return {"tensor": t, "op": "graph-input-or-initializer"}
        node = {"tensor": t, "op": n.op_type}
        if d > 0:
            node["inputs"] = [rec(i, d - 1) for i in n.input if i in prod]
        return node

    return rec(name, depth)


def main(weights: str, out: str) -> int:
    report = {"tool": f"onnx {onnx.__version__}", "models": {}}
    for f in sorted(glob.glob(os.path.join(weights, "*.onnx"))):
        m = onnx.load(f, load_external_data=False)
        g = m.graph
        inits = {t.name for t in g.initializer}

        def shp(v):
            return [d.dim_param or d.dim_value for d in v.type.tensor_type.shape.dim]

        report["models"][os.path.basename(f)] = {
            "sha256": _sha256(f),
            "size_bytes": os.path.getsize(f),
            "ir_version": m.ir_version,
            "opset": [[o.domain or "ai.onnx", o.version] for o in m.opset_import],
            "producer": f"{m.producer_name} {m.producer_version}",
            "doc_string": m.doc_string,
            "metadata_props": {p.key: p.value for p in m.metadata_props},
            "inputs": [
                {
                    "name": i.name,
                    "elem_type": onnx.TensorProto.DataType.Name(i.type.tensor_type.elem_type),
                    "shape": shp(i),
                }
                for i in g.input
                if i.name not in inits
            ],
            "outputs": [
                {
                    "name": o.name,
                    "elem_type": onnx.TensorProto.DataType.Name(o.type.tensor_type.elem_type),
                    "shape": shp(o),
                }
                for o in g.output
            ],
            "node_count": len(g.node),
            "parameter_count": int(sum(numpy_helper.to_array(t).size for t in g.initializer)),
            "external_data_tensors": [t.name for t in g.initializer if t.data_location == onnx.TensorProto.EXTERNAL],
            "custom_op_domains": sorted({n.domain for n in g.node if n.domain}),
            "op_counts": dict(collections.Counter(n.op_type for n in g.node).most_common()),
            "output_subgraphs": {o.name: output_subgraph(g, o.name) for o in g.output},
        }
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        json.dump(report, fh, indent=1)
        fh.write("\n")
    print(f"{len(report['models'])} models -> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
