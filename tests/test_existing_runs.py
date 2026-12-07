"""Regression check that a missing real vehicle cannot yield a valid low score."""
from pathlib import Path
import sys,shutil,uuid,unittest
SRC=Path(__file__).resolve().parents[1]/'src'
sys.path.insert(0,str(SRC/'calibration'/'evaluation'))
sys.path.insert(0,str(SRC/'calibration'))
from evaluate import evaluate_run,ROOT


class ExistingRunFailureTest(unittest.TestCase):
    @unittest.skipUnless((ROOT/'outputs/archive/south_only/sim/simulation.fcd.xml').exists(),'Existing project fixture unavailable')
    def test_missing_vehicle_invalidates_all_primary_metrics(self):
        parent=Path(__file__).resolve().parent
        run=parent/('test_missing_'+uuid.uuid4().hex)
        assert run.resolve().parent==parent and run.resolve().is_relative_to(ROOT)
        run.mkdir()
        try:
            source=ROOT/'outputs/archive/south_only/sim'
            for name in ['manifest.json','diagnostic.net.xml','complete_cohort.rou.xml','input_states.csv']:
                shutil.copy2(source/name,run/name)
            with (source/'simulation.fcd.xml').open(encoding='utf-8') as a,(run/'simulation.fcd.xml').open('w',encoding='utf-8') as b:
                for line in a:
                    if 'id="S1-211"' not in line:b.write(line)
            result=evaluate_run(run,make_plots=False)
            self.assertFalse(result['valid'])
            self.assertEqual(result['observable_simulated_exits'],100)
            self.assertIsNone(result['metrics']['entry_travel_time_mae_s'])
            self.assertIsNone(result['metrics']['movement_30s_count_mae_veh'])
            self.assertIsNone(result['objective'])
            self.assertTrue(any(e['trajectory']=='S1-211' for e in result['diagnostics']))
        finally:
            assert run.resolve().parent==parent and run.name.startswith('test_missing_')
            shutil.rmtree(run)


if __name__=='__main__':unittest.main()
