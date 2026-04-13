# Makefile for nir_camera_driver

CXX = g++
CXXFLAGS = -std=c++11 -Wall -O2 -I./include `pkg-config --cflags opencv4` 
LDFLAGS = -L./linux64/lib -lhcnetsdk -lhpr -Wl,-rpath=./linux64/lib:./linux64/lib/HCNetSDKCom -lpthread -ldl `pkg-config --libs opencv4`

TARGET = main
SRCS = src/main.cpp
OBJS = $(SRCS:.cpp=.o)

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CXX) $(CXXFLAGS) -o $(TARGET) $(OBJS) $(LDFLAGS)

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET)
