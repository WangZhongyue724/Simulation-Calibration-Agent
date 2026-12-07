from pathlib import Path
import sys,unittest
import numpy as np
import pandas as pd
SRC=Path(__file__).resolve().parents[1]/'src'
sys.path.insert(0,str(SRC/'calibration'/'evaluation'))
sys.path.insert(0,str(SRC/'calibration'))
from evaluate import crossing,interval_stats,error_stats,extract,load_protocol,count_tables


class EvaluatorTests(unittest.TestCase):
    def test_interpolated_directed_lateral_crossing(self):
        g=pd.DataFrame(dict(t=[0.,.1],x=[1.,3.],y=[9.,11.]))
        gate=dict(axis='y',value=10,sign=1,lateral_min=1.5,lateral_max=2.5)
        self.assertAlmostEqual(crossing(g,gate),.05)
        self.assertIsNone(crossing(g,{**gate,'sign':-1}))
        self.assertIsNone(crossing(g,{**gate,'lateral_max':1.9}))

    def test_gap_never_creates_event(self):
        g=pd.DataFrame(dict(t=[0.,.3],x=[0.,0.],y=[9.,11.]))
        self.assertIsNone(crossing(g,dict(axis='y',value=10,sign=1,lateral_min=-1,lateral_max=1)))

    def test_reverse_direction_crossing(self):
        g=pd.DataFrame(dict(t=[1.,1.1],x=[26.,24.],y=[120.,120.]))
        gate=dict(axis='x',value=25,sign=-1,lateral_min=110,lateral_max=130)
        self.assertAlmostEqual(crossing(g,gate),1.05)

    def test_stop_threshold_and_duration_interpolation(self):
        x=interval_stats([0,1,2],[1,0,1],0,2,.5,1)
        self.assertAlmostEqual(x['stopped_time_s'],1)
        self.assertEqual(x['stop_count'],1)
        self.assertAlmostEqual(x['mean_speed_m_s'],.5)
        y=interval_stats([0,1,2],[1,0,1],0,1.4,.5,1)
        self.assertEqual(y['stop_count'],0)

    def test_stop_time_not_row_count(self):
        a=interval_stats([0,.5,1,1.5,2],[0]*5,0,2)
        b=interval_stats(np.linspace(0,2,21),np.zeros(21),0,2)
        self.assertEqual(a,b)
        self.assertEqual(a['stopped_time_s'],2)

    def test_distribution_and_vehicle_pairing_are_distinct(self):
        x=error_stats([10,30],[30,10])
        self.assertEqual(x['w1'],0)
        self.assertEqual(x['mae'],20)
        self.assertEqual(error_stats([],[])['mae'],None)

    def test_missing_vehicle_retained_not_deleted(self):
        cohort=pd.DataFrame([dict(trajectory='S1-1',exit_side='N',movement='straight')])
        plan=pd.DataFrame([dict(trajectory='S1-1',input_time_s=0,kind='initial',x=2,y=160,speed_m_s=1)]).set_index('trajectory')
        samples=pd.DataFrame(columns=['trajectory','t','x','y','speed'])
        table,errors=extract(samples,cohort,plan,load_protocol())
        self.assertEqual(len(table),1)
        self.assertEqual(table.status.iloc[0],'missing_vehicle')
        self.assertEqual(len(errors),1)

    def test_counts_zero_fill_and_half_open_bins(self):
        table=pd.DataFrame([dict(exit_side='N',exit_s=30.,status='ok')])
        counts,curves=count_tables(table,table,load_protocol())
        g=counts[counts.exit_side=='N']
        self.assertEqual(len(g),14)
        self.assertEqual(g.observed.iloc[0],0)
        self.assertEqual(g.observed.iloc[1],1)
        self.assertEqual(g.observed.sum(),1)
        self.assertEqual(counts[counts.exit_side=='W'].observed.sum(),0)


if __name__=='__main__':unittest.main()
