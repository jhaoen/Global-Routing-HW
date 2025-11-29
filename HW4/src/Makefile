CXX =/opt/homebrew/bin/g++-15
CXXFLAGS = -std=c++17 -O0 -Wall -g

BINDIR = ../bin
SRC = hw4.cpp
TARGET = $(BINDIR)/hw4

.DEFAULT_GOAL := rebuild
rebuild: clean all

all: $(TARGET)

$(TARGET): $(SRC)
	@mkdir -p $(BINDIR)
	$(CXX) $(CXXFLAGS) -o $(TARGET) $(SRC)

run: all
	@timeout 450 $(TARGET) $(ARGS)

# Run specific test cases
test1: all
	@timeout 450 $(TARGET) ../testcase/public1.txt ../output/public1.out

test2: all
	@timeout 450 $(TARGET) ../testcase/public2.txt ../output/public2.out

test3: all
	@timeout 450 $(TARGET) ../testcase/public3.txt ../output/public3.out

test4: all
	@timeout 450 $(TARGET) ../testcase/public4.txt ../output/public4.out


clean:
	@rm -rf $(BINDIR)

.PHONY: all run test test1 test2 test3 test4 clean rebuild
