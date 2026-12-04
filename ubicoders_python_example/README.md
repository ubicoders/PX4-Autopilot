# ubicoders_python_example

The Python side of LAB 5: a script that asks PX4 over MAVLink whether a number is prime.

You create the files of this folder in LAB 5, steps 5.12 to 5.14 of `ubicoders_lab/README.md`:

- `make_dialect.sh` makes the Python MAVLink module `ubicoders_msgs.py` from `src/modules/mavlink/dialects/ubicoders_msgs.xml`.
- `requirements.txt` lists the Python packages.
- `ask_prime.py` sends `UBICODERS_PRIME_REQUEST` and prints the answer from `UBICODERS_PRIME_RESULT`.
