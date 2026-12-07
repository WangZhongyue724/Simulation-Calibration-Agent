from pathlib import Path
import sys,unittest
SRC=Path(__file__).resolve().parents[1]/'src'
sys.path.insert(0,str(SRC/'calibration'/'evaluation'))
sys.path.insert(0,str(SRC/'calibration'))
from run import settings


class ModelSettingsTest(unittest.TestCase):
    def test_explicit_baseline_and_active_parameter(self):
        model,p=settings({'tau':1.1})
        self.assertEqual(model['car_follow_model'],'Krauss')
        self.assertEqual(model['lane_change_model'],'LC2013')
        self.assertEqual(p['tau'],1.1)
        self.assertEqual(p['speedFactor'],1)

    def test_locked_or_nonsense_parameters_rejected(self):
        for override in [{'speedFactor':1.1},{'decel':3},{'tau':float('nan')},{'tau':.01},{'length':2},{'accel':True}]:
            with self.subTest(override=override):
                with self.assertRaises(ValueError):settings(override)


if __name__=='__main__':unittest.main()
