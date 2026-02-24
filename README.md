# Global Routing
The implementation is based on NTHU Route2.0, A* search, Monotonic Routing
## Flow Chart
<img width="310" height="698" alt="圖片 1" src="https://github.com/user-attachments/assets/aca3882c-6fee-44c0-bbbf-fbb8bdf35f72" />

## How to Compile

To compile the source code, use the `make` command. This will create an executable file named `hw4` inside the `../bin/` directory.

```bash
make
```

---

## How to Run

To execute the program, use the `make run` command and pass the required command-line arguments through the `ARGS` variable.

The program requires two arguments: `<input file> <output file>`.

**Note:** The paths for the input and output files must be relative to the `src/` directory.

### Example

Here is an example of how to run the program with the `public1.txt` test case:

```bash
make run ARGS="../testcase/public1.txt ../output/public1.txt"
```

---

## How to Clean

To remove all compiled files and the `bin/` directory, use the `make clean` command.

```bash
make clean
```
