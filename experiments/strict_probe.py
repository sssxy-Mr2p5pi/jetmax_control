"""Check the SiliconFlow strict-schema contract and connection reuse without ROS."""
import json
import os
import socket
import sys
import time

from direct_route import PhysicalRoutePool
from astrbot_ex.core.decision.backends.openai_json import BindingError, OpenAIJsonBackend, OpenAIJsonConfig


def main():
    for var in ("http_proxy", "https_proxy", "all_proxy"):
        os.environ.pop(var, None)
        os.environ.pop(var.upper(), None)
    # A fresh schema-specific nonce distinguishes compliance from blindly returning the prompt.
    # No motion, image, or local file content appears in the request.
    model = "Qwen/Qwen3-VL-8B-Instruct"
    client = OpenAIJsonBackend(OpenAIJsonConfig(base_url="https://api.siliconflow.cn/v1", model=model,
        auth_mode="bearer", response_format="json_schema", allow_live_http=True),
        secret_provider=lambda: key, pool=PhysicalRoutePool())
    key = sys.stdin.readline().strip()
    rows = []
    try:
        for i in range(5):
            code = os.urandom(6).hex()
            schema = {"type":"object", "additionalProperties":False, "required":["status","probe"],
                      "properties":{"status":{"type":"string","enum":["wait"]},
                                    "probe":{"anyOf":[{"type":"string","enum":[code]}, {"type":"null"}]}}}
            timings = {}
            row = {"i":i+1, "started_ns":time.monotonic_ns(), "timings":timings}
            try:
                reply = client._request([{"role":"system","content":"Return JSON conforming to the supplied schema."},
                    {"role":"user","content":"Wait. Use the allowed non-null probe value."}], schema, timings)
                row.update(http_status=200, reply=reply, schema_ok=reply in ({"status":"wait","probe":code},
                                                                            {"status":"wait","probe":None}))
            except BindingError as exc:
                row.update(error=exc.code, schema_ok=False)
            rows.append(row)
            row["ended_ns"] = time.monotonic_ns()
            if not row["schema_ok"]:
                break
        stats = client.transport_statistics()
    finally:
        client.close()
    print(json.dumps({"host":socket.gethostname(),"model":model,"response_format":"json_schema","strict":True,
                      "stages":rows,"before_close":stats,"after_close":client.transport_statistics()},indent=2))
    return int(len(rows) != 5 or not all(row["schema_ok"] for row in rows))


if __name__ == "__main__":
    sys.exit(main())
