#pragma once

#include <iostream>
#include <fstream>
#include <vector>
#include "stdio.h"

class BinaryFileHandler {
public:
    // Constructor with the file name
    BinaryFileHandler(const std::string& fileName, int read_start = 0, int read_end = -1) : fileName(fileName), start(read_start), end(read_end) {}

    // Write vector to binary file
    template<typename T, typename U>
    bool writeVector(const std::vector<T, U>& data) {
        std::ofstream outputFile(fileName, std::ios::binary);
        if (!outputFile.is_open()) {
            std::cerr << "Error opening file for writing: " << fileName << std::endl;
            return false;
        }

        // Write the size of the vector
        size_t size = data.size();
        outputFile.write(reinterpret_cast<const char*>(&size), sizeof(size_t));

        // Write the vector elements
        outputFile.write(reinterpret_cast<const char*>(data.data()), sizeof(T) * size);

        // Close the file
        outputFile.close();
        return true;
    }

    // Write array to binary file
    template<typename T>
    bool writeArray(T* data, int size) {
        std::ofstream outputFile(fileName, std::ios::binary);
        if (!outputFile.is_open()) {
            std::cerr << "Error opening file for writing: " << fileName << std::endl;
            return false;
        }

        outputFile.write(reinterpret_cast<const char*>(&size), sizeof(int));

        // Write the vector elements
        outputFile.write(reinterpret_cast<const char*>(data), sizeof(T) * size);

        // Close the file
        outputFile.close();
        return true;
    }

    // Write int to binary file
    bool writeInt(int& data) {
        /*
        std::ofstream outputFile(fileName, std::ios::binary);
        if (!outputFile.is_open()) {
            std::cerr << "Error opening file for writing: " << fileName << std::endl;
            return false;
        }

        outputFile.write(reinterpret_cast<const char*>(&data), sizeof(int));

        // Close the file
        outputFile.close(); */

        FILE *fp = fopen(fileName.c_str(), "wb");
        if(fp == NULL) {
            printf("error creating file \n");
            return false;
        }
        int val = data;
        fwrite(&val, sizeof(val), 1, fp);
        fclose(fp);
        return true;
    }

    // Read vector from binary file
    template<typename T, typename U>
    bool readVector(std::vector<T, U>& data) {
        std::ifstream inputFile(fileName, std::ios::binary);
        if (!inputFile.is_open()) {
            std::cerr << "Error opening file for reading: " << fileName << std::endl;
            return false;
        }

        // Read the size of the vector
        size_t size;
        inputFile.read(reinterpret_cast<char*>(&size), sizeof(size_t));

        // custom read range
        if( end != -1 && (end - start) < size){
            size = (end - start);
        }

        // ignore characters at the beginning
        if(start > 0){
            inputFile.ignore(sizeof(T) * start);
        }

        // Resize the vector
        data.resize(size);

        // Read the vector elements
        inputFile.read(reinterpret_cast<char*>(data.data()), sizeof(T) * size);

        // Close the file
        inputFile.close();
        return true;
    }

    // Read int from binary file
    bool readInt(int& data) {
        std::ifstream inputFile(fileName, std::ios::binary);
        if (!inputFile.is_open()) {
            std::cerr << "Error opening file for reading: " << fileName << std::endl;
            return false;
        }

        inputFile.read(reinterpret_cast<char*>(&data), sizeof(int));

        // Close the file
        inputFile.close();
        return true;
    }

    // Read into array from binary file
    // input 1: T* data : the data array to read into
    // output 2: int& size: the size of the array instantiated
    template<typename T>
    bool readArray(T*& data, int& size) {
        std::ifstream inputFile(fileName, std::ios::binary);
        if (!inputFile.is_open()) {
            std::cerr << "Error opening file for reading: " << fileName << std::endl;
            return false;
        }

        // Read the size of the vector
        inputFile.read(reinterpret_cast<char*>(&size), sizeof(int));

        // Skip forward 4 bytes from the current position
        inputFile.seekg(4, std::ios::cur);

        data = new T[size];

        printf("Reading %d elements of size %d bytes each from %s \n", size, sizeof(T), fileName.c_str());

        // Read the vector elements
        inputFile.read(reinterpret_cast<char*>(data), sizeof(T) * size);

        // Close the file
        inputFile.close();
        return true;
    }

    // Read into array from binary file
    template<typename T>
    bool readArray(T*& data) {
        std::ifstream inputFile(fileName, std::ios::binary);
        if (!inputFile.is_open()) {
            std::cerr << "Error opening file for reading: " << fileName << std::endl;
            return false;
        }

        // Read the size of the vector
        int size;
        inputFile.read(reinterpret_cast<char*>(&size), sizeof(int));

        // Skip forward 4 bytes from the current position
        inputFile.seekg(4, std::ios::cur);

        data = new T[size];

        printf("Reading %d elements of size %d bytes each from %s \n", size, sizeof(T), fileName.c_str());

        // Read the vector elements
        inputFile.read(reinterpret_cast<char*>(data), sizeof(T) * size);

        // Close the file
        inputFile.close();
        return true;
    }


private:
    std::string fileName;
    int start;
    int end;
};

/*int main() {
    // Example usage
    BinaryFileHandler fileHandler("example.bin");

    // Data to be written to the file
    std::vector<int> dataToWrite = {1, 2, 3, 4, 5};

    // Write the vector to the file
    if (fileHandler.writeVector(dataToWrite)) {
        std::cout << "Vector successfully written to file." << std::endl;
    } else {
        std::cerr << "Failed to write vector to file." << std::endl;
    }

    // Read the vector from the file
    std::vector<int> dataRead;
    if (fileHandler.readVector(dataRead)) {
        std::cout << "Vector successfully read from file:" << std::endl;
        for (const auto& element : dataRead) {
            std::cout << element << " ";
        }
        std::cout << std::endl;
    } else {
        std::cerr << "Failed to read vector from file." << std::endl;
    }

    return 0;
} */
