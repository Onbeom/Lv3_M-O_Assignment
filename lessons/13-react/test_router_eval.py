import unittest
from router_eval import parse,score
class RouterEvalTests(unittest.TestCase):
    def test_schema_duplicate_nonfinite_and_extra(self):
        for raw in ('{"intent":"chat","goal":"","reply":"안녕","intent":"robot"}',
                    '{"intent":"robot","goal":"캔","reply":"","x":1}',
                    '{"intent":"robot","goal":NaN,"reply":""}',
                    '{"intent":"robot","goal":"","reply":""}'):
            with self.assertRaises(ValueError):parse(raw)
    def test_intent_scoring_is_not_motion_authorization(self):
        r=score({'id':'r1','expected_intent':'robot'},'{"intent":"robot","goal":"캔을 수거해","reply":""}')
        self.assertTrue(r['intent_match']);self.assertFalse(r['automatic_execution_allowed']);self.assertFalse(r['goal_semantics_manually_verified'])
    def test_tts_stopword_recorded(self):
        r=score({'id':'c1','expected_intent':'chat'},'{"intent":"chat","goal":"","reply":"정지 중이에요"}')
        self.assertTrue(r['forbidden_tts']);self.assertTrue(r['intent_match'])
if __name__=='__main__':unittest.main()
