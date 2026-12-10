#pragma once
// Interfaccia del risolutore LKH: solo la funzione. Porting ROS2 (30 novembre 2026): prima questo
// header includeva LKH.h, che DEFINISCE le variabili globali di LKH; con GCC >= 10 (-fno-common)
// ogni file C++ che lo includeva le ridefiniva e il collegamento falliva. LKH.h ora lo include
// solo lkh_interface.cpp.
int solveTSPLKH(const char* input_file);
