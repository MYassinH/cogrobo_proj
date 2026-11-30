"""Verify affinity restoration using a disposable child, never the live robot."""
import json,os,subprocess,sys,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'haptic'))
from cpu_budget import reserve,restore,_started


@unittest.skipIf(not hasattr(os,'sched_getaffinity') or len(os.sched_getaffinity(0))<6,'Requires Linux with six CPUs')
class CpuBudgetTests(unittest.TestCase):
    def setUp(self):
        self.child=subprocess.Popen(['sleep','60']);self.original=sorted(os.sched_getaffinity(self.child.pid))
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);(self.root/'logs').mkdir()

    def tearDown(self):
        self.child.terminate();self.child.wait(5);self.tmp.cleanup()

    def test_allocation_restores_exact_original_affinity(self):
        with patch('cpu_budget.Path.home',return_value=self.root):
            state=reserve(self.root,self.child.pid)
        self.assertEqual(sorted(os.sched_getaffinity(self.child.pid)),state['control_cpus'])
        self.assertEqual({p['pid'] for p in state['processes']},{self.child.pid})
        with patch('cpu_budget.Path.home',return_value=self.root):
            again=reserve(self.root,self.child.pid)
        self.assertEqual(again['threads'],state['threads'])
        self.assertGreater(restore(self.root),0)
        self.assertEqual(sorted(os.sched_getaffinity(self.child.pid)),self.original)
        self.assertFalse((self.root/'logs/touchx-cpu-allocation.json').exists())

    def test_reused_thread_identity_cannot_be_changed(self):
        os.sched_setaffinity(self.child.pid,self.original[:1])
        item={'pid':self.child.pid,'tid':self.child.pid,'started':_started(Path('/proc')/str(self.child.pid))+'-old',
              'original':self.original}
        (self.root/'logs/touchx-cpu-allocation.json').write_text(json.dumps({'threads':[item]}))
        self.assertEqual(restore(self.root),0)
        self.assertEqual(sorted(os.sched_getaffinity(self.child.pid)),self.original[:1])


if __name__=='__main__':unittest.main()
