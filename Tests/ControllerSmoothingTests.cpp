#include <cstdio>

int RunPoseStabilizerTests();
int RunControllerPoseSmoothingTests();
int RunConfigPersistenceTests();

int main() {
	const int poseStabilizerResult = RunPoseStabilizerTests();
	const int controllerSmoothingResult = RunControllerPoseSmoothingTests();
	const int configPersistenceResult = RunConfigPersistenceTests();
	return poseStabilizerResult || controllerSmoothingResult || configPersistenceResult ? 1 : 0;
}