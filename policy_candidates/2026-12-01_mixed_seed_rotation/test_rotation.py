import unittest
from rotate import passes, proposal, qualifies, failed_anchor
from stage_variant import BASE, OPTIONS


def row(seed=3803, seconds=180., gap=4., freeze=10., strict=True):
    return dict(seed=seed,elapsed_sim_s=seconds,freeze_pct=freeze,max_no_navigate_s=gap,
                strict_pass=strict,raw_strict_pass=strict)


class RotationTest(unittest.TestCase):
    def test_starts_with_measured_backup_delay_and_visits_every_alternative(self):
        self.assertEqual(proposal(BASE,0),(0.,0))
        for current in OPTIONS:
            self.assertEqual({proposal(current,i) for i in range(len(OPTIONS)-1)},set(OPTIONS)-{current})

    def test_no_promotion_from_only_one_seed_or_failed_strict(self):
        self.assertFalse(qualifies([(row(),row(seconds=150.))]))
        self.assertFalse(qualifies([(row(),row(strict=False)),(row(),row(seconds=150.))]))

    def test_keeps_previously_passing_constraints_and_needs_a_measured_improvement(self):
        self.assertTrue(qualifies([(row(gap=7.),row()),(row(),row())]))
        self.assertFalse(qualifies([(row(gap=7.),row()),(row(),row(gap=5.01))]))
        self.assertFalse(qualifies([(row(),row(seconds=179.)),(row(),row(seconds=179.))]))
        self.assertTrue(qualifies([(row(),row(seconds=170.)),(row(),row(seconds=175.))]))
        self.assertFalse(passes(row(seed=3701,seconds=300.1)))


def test_failed_anchor_veto_matches_both_source_and_world(tmp_path):
    import hashlib
    w = tmp_path/'seed-3802/world'
    w.mkdir(parents=True)
    (w/'osp_studio.sdf').write_bytes(b'matched')
    failed = dict(row(seed=3802, strict=False), source_settings_sha256='old',
                  world_sha256=hashlib.sha256(b'matched').hexdigest())
    assert failed_anchor([failed], {'source_settings_sha256':'old'}, tmp_path) is failed
    assert failed_anchor([failed], {'source_settings_sha256':'new'}, tmp_path) is None
    (w/'osp_studio.sdf').write_bytes(b'different')
    assert failed_anchor([failed], {'source_settings_sha256':'old'}, tmp_path) is None
