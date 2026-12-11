"""Run the UI:  python -m ui [--port 8050] [--host 127.0.0.1] [--cpu]"""
import argparse
import os

# low-end default: single-threaded BLAS (must be set before NumPy is imported)
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
    os.environ.setdefault(_v, "1")


def main():
    ap = argparse.ArgumentParser(description="Mergen mission simulator UI")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8050)
    ap.add_argument("--cpu", action="store_true", help="never probe for a GPU")
    a = ap.parse_args()
    if a.cpu:
        os.environ["MERGEN_FORCE_CPU"] = "1"
    from .server import make_server
    srv = make_server(a.host, a.port)
    print(f"Mergen UI on http://{a.host}:{srv.server_address[1]}  (Ctrl+C to quit)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
