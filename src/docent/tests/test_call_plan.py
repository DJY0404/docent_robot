import os, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from docent_robot.call_plan import CallQueue,find_exhibit
from docent_robot.tour_plan import Stop



class CallTests(unittest.TestCase):
    
    #넣고 꺼내면 순서대로 나온다
    def test_add_then_next_in_order(self):
        q = CallQueue()                       # 1. 준비
        q.add('E1')                           # 2. 실행
        q.add('E4')
        self.assertEqual(len(q),2)
        self.assertEqual(q.next(), 'E1')      # 3. 확인
        self.assertEqual(len(q), 1)       # 꺼냈으니 하나 남음
        self.assertEqual(q.next(), 'E4')
        self.assertIsNone(q.next())
    
    #대기열에 있는 걸 또 넣으면 False
    def test_duplicates_in_queue(self):
        q = CallQueue()
        self.assertTrue(q.add('E1'))      
        self.assertFalse(q.add('E1'))
        self.assertEqual(q.next(),'E1')
        self.assertIsNone(q.next())


    #가는 중인 걸 또 넣으면 False, done() 뒤에는 True
    def test_add_route_in_progress(self):
        q = CallQueue()
        self.assertTrue(q.add('E1'))     
        self.assertEqual(q.next(),'E1')
        self.assertFalse(q.add('E1'))
        q.done()
        self.assertTrue(q.add('E1'))
    
    #clear() 뒤에는 next()가 None
    def test_clear(self):
        q = CallQueue()
        self.assertTrue(q.add('E1'))       
        self.assertTrue(q.add('E2'))      
        q.next()
        q.clear()
        self.assertIsNone(q.next())
        self.assertTrue(q.add('E1'))     

STOPS = [Stop('E1', 'a', 0, 0, 0,(0,2,0)), Stop('E2', 'b', 5, 0, 0, (5,2,0)), Stop('Home', 'h', 10, 10, 0)]

class FindTest(unittest.TestCase):

    def test_nearest(self):
        self.assertEqual(find_exhibit(0.3, 1.0, STOPS).id, 'E1')

    def test_other_exhibit(self):
        self.assertEqual(find_exhibit(5.0,1.5,STOPS).id,'E2')

    def test_too_far(self):
        self.assertIsNone(find_exhibit(2.5,5.0,STOPS))

    def test_not_exhibit(self):
        self.assertIsNone(find_exhibit(10,10,STOPS))
    
       



if __name__ == '__main__':
    unittest.main()