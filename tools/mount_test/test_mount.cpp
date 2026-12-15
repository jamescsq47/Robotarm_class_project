#undef NDEBUG
#include <cassert>
#include <fstream>
#include "mount_heading.h"
#include "mount_beam.h"
#include "car.h"
static const CarMount car = MISSION_MOUNT_VALUES;
static const long tag = MISSION_MOUNT_TAG;
#undef MISSION_MOUNT_TAG
#undef MISSION_MOUNT_VALUES
#include "wand.h"
static const WandMount wand = MISSION_MOUNT_VALUES;

int main() {
    assert(tag == MISSION_MOUNT_TAG && tag);
    std::ifstream data("vectors.txt");
    float raw[3], acc[3], expected[3], field[3], h, measured, beam[3];
    int count=0;
    while (data >> raw[0] >> raw[1] >> raw[2] >> acc[0] >> acc[1] >> acc[2]
                >> expected[0] >> expected[1] >> expected[2]
                >> field[0] >> field[1] >> field[2] >> h) {
        assert(mountBeam(wand, acc, raw, beam));
        for (int i=0;i<3;i++) assert(fabsf(beam[i]-expected[i])<1e-4f);
        assert(MountHeading(&car,field,&measured));
        assert(cosf(measured-h)>.99999f);
        ++count;
    }
    assert(count==560);
    assert(!MountHeading(&car,car.centre,&measured));
    assert(!mountBeam(wand,acc,wand.bias,beam));
}
