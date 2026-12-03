package orbit

import (
	"math"
	"sort"
)

// NMOptions configures NelderMead; zero values mean the defaults (400 iterations, 1e-8).
type NMOptions struct {
	MaxIter int
	Tol     float64
}

// NMResult is the outcome of NelderMead.
type NMResult struct {
	X     []float64
	Fx    float64
	Iters int
}

// NelderMead is a Nelder-Mead simplex minimiser (derivative-free; cost functions here run the
// patched-conic predictor).
func NelderMead(f func(x []float64) float64, x0, step []float64, opts NMOptions) NMResult {
	n := len(x0)
	maxIter := opts.MaxIter
	if maxIter == 0 {
		maxIter = 400
	}
	tol := opts.Tol
	if tol == 0 {
		tol = 1e-8
	}
	simplex := [][]float64{append([]float64(nil), x0...)}
	for i := 0; i < n; i++ {
		x := append([]float64(nil), x0...)
		x[i] += step[i]
		simplex = append(simplex, x)
	}
	vals := make([]float64, len(simplex))
	for i, s := range simplex {
		vals[i] = f(s)
	}
	it := 0
	for ; it < maxIter; it++ {
		order := make([]int, len(vals))
		for i := range order {
			order[i] = i
		}
		sort.SliceStable(order, func(a, b int) bool { return vals[order[a]]-vals[order[b]] < 0 })
		ns := make([][]float64, len(order))
		nv := make([]float64, len(order))
		for k, i := range order {
			ns[k] = simplex[i]
			nv[k] = vals[i]
		}
		simplex, vals = ns, nv
		if math.Abs(vals[n]-vals[0]) <= tol*(math.Abs(vals[0])+tol) {
			break
		}
		c := make([]float64, n)
		for i := 0; i < n; i++ {
			for j := 0; j < n; j++ {
				c[j] += simplex[i][j] / float64(n)
			}
		}
		pt := func(t float64) []float64 {
			out := make([]float64, n)
			for j, cj := range c {
				out[j] = cj + t*(simplex[n][j]-cj)
			}
			return out
		}
		xr := pt(-1)
		fr := f(xr)
		if fr < vals[0] {
			xe := pt(-2)
			fe := f(xe)
			if fe < fr {
				simplex[n] = xe
				vals[n] = fe
			} else {
				simplex[n] = xr
				vals[n] = fr
			}
		} else if fr < vals[n-1] {
			simplex[n] = xr
			vals[n] = fr
		} else {
			var xc []float64
			if fr < vals[n] {
				xc = pt(-0.5)
			} else {
				xc = pt(0.5)
			}
			fc := f(xc)
			if fc < jmin(fr, vals[n]) {
				simplex[n] = xc
				vals[n] = fc
			} else {
				for i := 1; i <= n; i++ {
					nx := make([]float64, n)
					for j, v := range simplex[i] {
						nx[j] = simplex[0][j] + 0.5*(v-simplex[0][j])
					}
					simplex[i] = nx
					vals[i] = f(simplex[i])
				}
			}
		}
	}
	bi := 0
	for i, v := range vals {
		if v < vals[bi] {
			bi = i
		}
	}
	return NMResult{X: simplex[bi], Fx: vals[bi], Iters: it}
}

// LeastSquares minimises |res(x)|^2 by Levenberg-Marquardt with forward-difference Jacobians
// (steps h). Good for shooting problems (aim a trajectory at a point): with more unknowns than
// residuals it takes the smallest correction, so it also suits "small adjustments" from a near
// solution. Returns the best x and its squared residual norm.
func LeastSquares(res func(x []float64) []float64, x0, h []float64, maxIter int) ([]float64, float64) {
	n := len(x0)
	x := append([]float64(nil), x0...)
	r := res(x)
	norm2 := func(v []float64) float64 {
		s := 0.0
		for _, a := range v {
			s += a * a
		}
		return s
	}
	f := norm2(r)
	lambda := 1e-2
	for it := 0; it < maxIter && f > 1e-12; it++ {
		m := len(r)
		J := make([][]float64, m)
		for i := range J {
			J[i] = make([]float64, n)
		}
		for j := 0; j < n; j++ {
			xp := append([]float64(nil), x...)
			xp[j] += h[j]
			rp := res(xp)
			for i := 0; i < m; i++ {
				J[i][j] = (rp[i] - r[i]) / h[j]
			}
		}
		// normal equations
		A := make([][]float64, n)
		g := make([]float64, n)
		for a := 0; a < n; a++ {
			A[a] = make([]float64, n)
			for b := 0; b < n; b++ {
				s := 0.0
				for i := 0; i < m; i++ {
					s += J[i][a] * J[i][b]
				}
				A[a][b] = s
			}
			s := 0.0
			for i := 0; i < m; i++ {
				s += J[i][a] * r[i]
			}
			g[a] = -s
		}
		improved := false
		for tries := 0; tries < 8; tries++ {
			M := make([][]float64, n)
			for a := 0; a < n; a++ {
				M[a] = append([]float64(nil), A[a]...)
				// damping scaled to the parameter steps (keeps units sane)
				M[a][a] += lambda * (A[a][a] + 1/(h[a]*h[a])*1e-6)
			}
			dx := solveLinear(M, g)
			if dx == nil {
				lambda *= 10
				continue
			}
			xn := make([]float64, n)
			for a := range x {
				xn[a] = x[a] + dx[a]
			}
			rn := res(xn)
			if fn := norm2(rn); fn < f {
				x, r, f = xn, rn, fn
				lambda = jmax(lambda/3, 1e-7)
				improved = true
				break
			}
			lambda *= 10
		}
		if !improved {
			break
		}
	}
	return x, f
}

// solveLinear solves M x = b (Gaussian elimination, partial pivoting); nil when singular.
func solveLinear(M [][]float64, b []float64) []float64 {
	n := len(b)
	a := make([][]float64, n)
	for i := range M {
		a[i] = append(append([]float64(nil), M[i]...), b[i])
	}
	for c := 0; c < n; c++ {
		p := c
		for i := c + 1; i < n; i++ {
			if math.Abs(a[i][c]) > math.Abs(a[p][c]) {
				p = i
			}
		}
		if math.Abs(a[p][c]) < 1e-300 {
			return nil
		}
		a[c], a[p] = a[p], a[c]
		for i := c + 1; i < n; i++ {
			f := a[i][c] / a[c][c]
			for k := c; k <= n; k++ {
				a[i][k] -= f * a[c][k]
			}
		}
	}
	x := make([]float64, n)
	for i := n - 1; i >= 0; i-- {
		s := a[i][n]
		for k := i + 1; k < n; k++ {
			s -= a[i][k] * x[k]
		}
		x[i] = s / a[i][i]
	}
	return x
}
