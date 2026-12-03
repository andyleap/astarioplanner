// astarioplanner: an Astario orbit map and transfer planner served from the game's save folder.
//
// One self-contained binary: the web client (web/dist) is embedded, the latest save is read from
// disk and re-read whenever the game autosaves, and time runs on at 1× from the autosave. The page
// talks to it over /ws (see web/src/protocol.ts).
//
//	astarioplanner [-port 8724] [-craft <uid>] [-web <dir>] [saveDir]
//
// Build: see build.ps1 / build.sh (builds the web client, copies it into ./dist, then `go build`).
package main

import (
	"bufio"
	"embed"
	"encoding/json"
	"flag"
	"fmt"
	"io/fs"
	"log"
	"net"
	"net/http"
	"os"
	"os/exec"
	"path/filepath"
	"runtime"
	"strings"
	"sync"
	"time"

	"github.com/fsnotify/fsnotify"
)

//go:embed all:dist
var embedded embed.FS

// version is stamped by the build scripts (-ldflags "-X main.version=…").
var version = "dev"

// fatal prints a message a player can act on; when started by double-click (a console that closes
// on exit) it waits for Enter so the message can be read.
func fatal(format string, args ...any) {
	fmt.Fprintf(os.Stderr, "\nError: "+format+"\n", args...)
	if fi, err := os.Stdin.Stat(); err == nil && fi.Mode()&os.ModeCharDevice != 0 && runtime.GOOS == "windows" {
		fmt.Fprint(os.Stderr, "\nPress Enter to close.")
		_, _ = bufio.NewReader(os.Stdin).ReadString('\n')
	}
	os.Exit(1)
}

// openBrowser shows the map in the default browser (best effort).
func openBrowser(url string) {
	var cmd *exec.Cmd
	switch runtime.GOOS {
	case "windows":
		cmd = exec.Command("rundll32", "url.dll,FileProtocolHandler", url)
	case "darwin":
		cmd = exec.Command("open", url)
	default:
		cmd = exec.Command("xdg-open", url)
	}
	_ = cmd.Start()
}

func main() {
	port := flag.Int("port", 8724, "HTTP/WebSocket port")
	craft := flag.Uint64("craft", 0, "construct uid to focus (default: the one the player occupies)")
	webDir := flag.String("web", "", "serve the web client from this directory instead of the embedded copy")
	bind := flag.String("bind", "", "address to listen on (default: all interfaces, IPv4 and IPv6)")
	showVersion := flag.Bool("version", false, "print the version and exit")
	open := flag.Bool("open", true, "open the map in the default browser on start")
	contentPath := flag.String("content", "", "content definitions (content.json, or gzipped) instead of the embedded copy")
	flag.Usage = func() {
		fmt.Fprintf(os.Stderr, "usage: astarioplanner [flags] [saveDir | savesFolder]\n  a save folder is pinned; a saves folder (default %s) follows the most recently written save\n", defaultSavesRoot())
		flag.PrintDefaults()
	}
	flag.Parse()
	if *showVersion {
		fmt.Println("astarioplanner", version)
		return
	}
	log.Printf("Astario Planner %s", version)
	dir := defaultSavesRoot()
	if flag.NArg() > 0 {
		dir = flag.Arg(0)
	}
	dir, _ = filepath.Abs(dir)
	// a single save folder is pinned; a saves folder follows whichever save was written last
	root, follow := "", false
	if !isSaveDir(dir) {
		root, follow = dir, true
		latest, err := latestSave(root)
		if err != nil {
			fatal("no Astario saves found in %s.\nPass your saves folder (or one save folder) as the argument, e.g.\n  astarioplanner.exe \"C:\\path\\to\\Astario\\saves\"", root)
		}
		dir = latest
		log.Printf("following the most recently written save in %s", root)
	}

	ct, src, err := loadContent(*contentPath)
	if err != nil {
		fatal("content definitions (%s): %v", src, err)
	}
	if ct.usable() {
		log.Printf("content: %d blocks, %d fluids/items (game %s, %s)", len(ct.Blocks), len(ct.Matter), ct.Game, src)
	} else {
		log.Printf("content: none (%s) — mass/thrust unavailable; rebuild with the content table", src)
	}
	hub := newHub()
	// the planning session runs the orbit engine and keeps the shared plan (remembered per save)
	sess := newSession(hub)
	w := &watcher{dir: dir, root: root, follow: follow, focus: *craft, sess: sess, content: ct}
	if err := w.reload("startup"); err != nil {
		fatal("cannot read the save in %s: %v", dir, err)
	}
	go w.watch()
	go func() { // time runs on at 1× from the autosave (re-synced by every new save)
		for range time.Tick(500 * time.Millisecond) {
			sess.onTick(time.Now())
		}
	}()

	var static http.Handler
	if *webDir != "" {
		static = http.FileServer(http.Dir(*webDir))
	} else {
		sub, _ := fs.Sub(embedded, "dist")
		if _, err := fs.Stat(sub, "index.html"); err != nil {
			log.Printf("warning: no embedded web client (build with build.ps1/build.sh, or pass -web <web/dist>)")
		}
		static = http.FileServer(http.FS(sub))
	}
	mux := http.NewServeMux()
	mux.Handle("/", static)
	mux.HandleFunc("/ws", func(rw http.ResponseWriter, r *http.Request) {
		c, err := upgrade(rw, r)
		if err != nil {
			http.Error(rw, err.Error(), http.StatusBadRequest)
			return
		}
		c.onText = sess.handleMessage
		hub.add(c)
		c.sendJSON(helloMsg(w.current(), w.curDir()))
		sess.initial(c) // system, tick, plan state, prediction
		go func() { c.readLoop(); hub.remove(c) }()
	})
	mux.HandleFunc("/plan-snapshot.json", func(rw http.ResponseWriter, r *http.Request) {
		b := sess.snapshotJSON()
		if b == nil {
			http.Error(rw, "no plan made yet", http.StatusNotFound)
			return
		}
		rw.Header().Set("Content-Type", "application/json")
		_, _ = rw.Write(b)
	})
	mux.HandleFunc("/save.json", func(rw http.ResponseWriter, r *http.Request) {
		rw.Header().Set("Content-Type", "application/json")
		st := w.current()
		out := map[string]any{"dir": w.curDir(), "following": follow}
		if st != nil {
			out["time"] = st.tick.Seconds
			out["crafts"] = st.tick.Crafts
			out["focus"] = st.tick.Focus
		}
		enc := json.NewEncoder(rw)
		enc.SetIndent("", " ")
		_ = enc.Encode(out)
	})

	addr := net.JoinHostPort(*bind, fmt.Sprint(*port)) // "" = every interface
	ln, err := net.Listen("tcp", addr)
	if err != nil {
		fatal("cannot listen on port %d (%v).\nIs another Astario Planner already running? Start this one with a different port, e.g. -port %d", *port, err, *port+1)
	}
	log.Printf("Astario Planner (save: %s)", dir)
	for _, u := range lanURLs(*bind, *port) {
		log.Printf("  open %s", u)
	}
	log.Printf("  (other devices on your network — e.g. a phone for the burn guide — use the network address)")
	if *open {
		openBrowser(fmt.Sprintf("http://localhost:%d/", *port))
	}
	log.Fatal(http.Serve(ln, mux))
}

// lanURLs: the addresses other machines can use (all non-loopback interface addresses).
func lanURLs(bind string, port int) []string {
	if bind != "" && bind != "0.0.0.0" && bind != "::" {
		return []string{fmt.Sprintf("http://%s/", net.JoinHostPort(bind, fmt.Sprint(port)))}
	}
	urls := []string{fmt.Sprintf("http://localhost:%d/", port)}
	ifaces, _ := net.Interfaces()
	for _, ifc := range ifaces {
		if ifc.Flags&net.FlagUp == 0 || ifc.Flags&net.FlagLoopback != 0 {
			continue
		}
		addrs, _ := ifc.Addrs()
		for _, a := range addrs {
			ipn, ok := a.(*net.IPNet)
			if !ok || ipn.IP.IsLinkLocalUnicast() {
				continue
			}
			urls = append(urls, fmt.Sprintf("http://%s/  (%s)", net.JoinHostPort(ipn.IP.String(), fmt.Sprint(port)), ifc.Name))
		}
	}
	return urls
}

func defaultSavesRoot() string {
	home, _ := os.UserHomeDir()
	return filepath.Join(home, "AppData", "LocalLow", "Ondrej Hroch", "Astario", "saves")
}

func isSaveDir(d string) bool {
	_, err := os.Stat(filepath.Join(d, "header.json"))
	return err == nil
}

// latestSave: the save folder under root whose header.json was written most recently.
func latestSave(root string) (string, error) {
	ents, err := os.ReadDir(root)
	if err != nil {
		return "", err
	}
	best, bestT := "", time.Time{}
	for _, e := range ents {
		if !e.IsDir() {
			continue
		}
		fi, err := os.Stat(filepath.Join(root, e.Name(), "header.json"))
		if err == nil && fi.ModTime().After(bestT) {
			best, bestT = filepath.Join(root, e.Name()), fi.ModTime()
		}
	}
	if best == "" {
		return "", fmt.Errorf("no save folders (with header.json)")
	}
	return best, nil
}

func helloMsg(st *state, dir string) map[string]any {
	m := map[string]any{"type": "hello", "canControl": false, "source": "save: " + filepath.Base(dir), "version": version}
	if st != nil && !st.savedAt.IsZero() {
		m["savedAt"] = st.savedAt.UnixMilli()
		m["saveTime"] = st.tick.Seconds // game time of the autosave
	}
	return m
}

// ---- save watching ---------------------------------------------------------------------------

var watched = []string{"astronomy.json", "constructs.json", "header.json", "players.json"}

type watcher struct {
	root    string // saves folder when following the latest save
	follow  bool
	dir     string
	focus   uint64
	sess    *session
	content *content
	mu      sync.Mutex
	st      *state
	stamp   string
}

func (w *watcher) curDir() string {
	w.mu.Lock()
	defer w.mu.Unlock()
	return w.dir
}

func (w *watcher) current() *state {
	w.mu.Lock()
	defer w.mu.Unlock()
	return w.st
}

// signature of the watched files (size + mtime)
func (w *watcher) signature() string {
	var b strings.Builder
	for _, n := range watched {
		if fi, err := os.Stat(filepath.Join(w.curDir(), n)); err == nil {
			fmt.Fprintf(&b, "%s:%d:%d;", n, fi.Size(), fi.ModTime().UnixNano())
		}
	}
	return b.String()
}

// watch reloads when the game rewrites the save: fsnotify events on the save folder, debounced
// until the autosave (several files) has gone quiet. A half-written JSON fails to parse and is
// retried. A slow mtime poll backs up the watcher in case an event is missed.
func (w *watcher) watch() {
	const quiet = 1500 * time.Millisecond
	timer := time.NewTimer(time.Hour)
	timer.Stop()
	kick := func() { timer.Reset(quiet) }

	fw, err := fsnotify.NewWatcher()
	if err == nil {
		err = fw.Add(w.dir)
	}
	var events <-chan fsnotify.Event
	var errs <-chan error
	if err != nil {
		log.Printf("file watcher unavailable (%v); polling every 2 s", err)
	} else {
		events, errs = fw.Events, fw.Errors
		defer fw.Close()
	}
	pollEvery := 30 * time.Second
	if events == nil {
		pollEvery = 2 * time.Second
	}
	poll := time.NewTicker(pollEvery)
	defer poll.Stop()
	isWatched := func(name string) bool {
		base := filepath.Base(name)
		for _, n := range watched {
			if strings.EqualFold(base, n) {
				return true
			}
		}
		return false
	}
	latestTick := time.NewTicker(3 * time.Second)
	defer latestTick.Stop()
	for {
		select {
		case <-latestTick.C:
			if !w.follow {
				continue
			}
			if latest, err := latestSave(w.root); err == nil && latest != w.curDir() {
				old := w.curDir()
				if fw != nil {
					_ = fw.Remove(old)
					_ = fw.Add(latest)
				}
				w.mu.Lock()
				w.dir, w.stamp = latest, ""
				w.mu.Unlock()
				if err := w.reload("switched to save " + filepath.Base(latest)); err != nil {
					log.Printf("reload failed (will retry): %v", err)
				}
			}
		case ev := <-events:
			if isWatched(ev.Name) && ev.Op&(fsnotify.Write|fsnotify.Create|fsnotify.Rename) != 0 {
				kick()
			}
		case err := <-errs:
			log.Printf("file watcher: %v", err)
		case <-poll.C:
			if w.signature() != w.stamp {
				kick()
			}
		case <-timer.C:
			if w.signature() == w.stamp {
				continue // already up to date
			}
			if err := w.reload("save updated"); err != nil {
				log.Printf("reload failed (retrying): %v", err)
				timer.Reset(time.Second)
			}
		}
	}
}

func (w *watcher) reload(reason string) error {
	sig := w.signature()
	st, err := loadSave(w.curDir(), w.focus, w.content)
	if err != nil {
		return err
	}
	w.mu.Lock()
	w.st, w.stamp = st, sig
	w.mu.Unlock()
	focus := "none"
	if f := st.tick.Focus; f != nil {
		focus = fmt.Sprintf("%s (#%d) around %s", f.Name, f.UID, st.bodyName(f.Ref))
	}
	if f := st.tick.Focus; f != nil && f.Mass > 0 {
		focus += fmt.Sprintf(", %.1f t (dry %.1f t, stack %.1f t)", f.Mass/1000, f.DryMass/1000, f.StackMass/1000)
	}
	log.Printf("[save] %s: t=%.0f s, %d bodies, %d constructs, focus %s",
		reason, st.tick.Seconds, len(st.system.Bodies), len(st.tick.Crafts), focus)
	for _, n := range st.notes {
		log.Printf("[save]   note: %s", n)
	}
	w.sess.load(st, w.curDir(), reason) // tells the pages (and brings that save's own plan)
	return nil
}
