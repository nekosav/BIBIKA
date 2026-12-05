package main

import (
	"context"
	"encoding/json"
	"errors"
	"net/http"
	"sync"
	"sync/atomic"
	"time"

	"github.com/pion/interceptor"
	"github.com/pion/rtcp"
	"github.com/pion/webrtc/v4"
)

var vp8 = webrtc.RTPCodecCapability{MimeType: webrtc.MimeTypeVP8, ClockRate: 90000}

type videoRelay struct {
	api *webrtc.API
	mu  sync.Mutex
	pub *videoPublication
}

type videoPublication struct {
	peer  *webrtc.PeerConnection
	track *webrtc.TrackLocalStaticRTP
	ssrc  atomic.Uint32
	ctx   context.Context
	close context.CancelFunc
}

func newVideoRelay() (*videoRelay, error) {
	media := &webrtc.MediaEngine{}
	codec := webrtc.RTPCodecParameters{RTPCodecCapability: vp8, PayloadType: 96}
	codec.RTCPFeedback = []webrtc.RTCPFeedback{{Type: "nack", Parameter: "pli"}, {Type: "ccm", Parameter: "fir"}}
	if err := media.RegisterCodec(codec, webrtc.RTPCodecTypeVideo); err != nil {
		return nil, err
	}
	interceptors := &interceptor.Registry{}
	if err := webrtc.RegisterDefaultInterceptors(media, interceptors); err != nil {
		return nil, err
	}
	api := webrtc.NewAPI(webrtc.WithMediaEngine(media), webrtc.WithInterceptorRegistry(interceptors))
	return &videoRelay{api: api}, nil
}

func (relay *videoRelay) replace(next *videoPublication) {
	relay.mu.Lock()
	old := relay.pub
	relay.pub = next
	relay.mu.Unlock()
	if old != nil {
		old.shutdown()
	}
}

func (relay *videoRelay) remove(pub *videoPublication) {
	relay.mu.Lock()
	if relay.pub != pub {
		relay.mu.Unlock()
		return
	}
	relay.pub = nil
	relay.mu.Unlock()
	pub.shutdown()
}

func (pub *videoPublication) shutdown() {
	pub.close()
	_ = pub.peer.Close()
}

func (pub *videoPublication) requestKeyframe() {
	if ssrc := pub.ssrc.Load(); ssrc != 0 {
		_ = pub.peer.WriteRTCP([]rtcp.Packet{&rtcp.PictureLossIndication{MediaSSRC: ssrc}})
	}
}

func answerVideoOffer(w http.ResponseWriter, r *http.Request, peer *webrtc.PeerConnection, direction string) (*webrtc.SessionDescription, error) {
	var offer webrtc.SessionDescription
	if err := json.NewDecoder(http.MaxBytesReader(w, r.Body, 64<<10)).Decode(&offer); err != nil || offer.Type != webrtc.SDPTypeOffer {
		return nil, errors.New("expected a WebRTC SDP offer")
	}
	if err := peer.SetRemoteDescription(offer); err != nil {
		return nil, err
	}
	answer, err := peer.CreateAnswer(nil)
	if err != nil {
		return nil, err
	}
	sdp, err := answer.Unmarshal()
	if err != nil {
		return nil, err
	}
	if len(sdp.MediaDescriptions) != 1 || sdp.MediaDescriptions[0].MediaName.Media != "video" || sdp.MediaDescriptions[0].MediaName.Port.Value == 0 {
		return nil, errors.New("expected one VP8 video track")
	}
	if _, ok := sdp.MediaDescriptions[0].Attribute(direction); !ok {
		return nil, errors.New("unexpected video track direction")
	}
	gathered := webrtc.GatheringCompletePromise(peer)
	if err := peer.SetLocalDescription(answer); err != nil {
		return nil, err
	}
	ctx, cancel := context.WithTimeout(r.Context(), 8*time.Second)
	defer cancel()
	select {
	case <-ctx.Done():
		return nil, ctx.Err()
	case <-gathered:
		return peer.LocalDescription(), nil
	}
}

func (relay *videoRelay) publish(w http.ResponseWriter, r *http.Request) {
	peer, err := relay.api.NewPeerConnection(webrtc.Configuration{})
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	track, err := webrtc.NewTrackLocalStaticRTP(vp8, "camera", "carla")
	if err == nil {
		_, err = peer.AddTransceiverFromKind(webrtc.RTPCodecTypeVideo, webrtc.RTPTransceiverInit{Direction: webrtc.RTPTransceiverDirectionRecvonly})
	}
	if err != nil {
		_ = peer.Close()
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	ctx, cancel := context.WithCancel(context.Background())
	pub := &videoPublication{peer: peer, track: track, ctx: ctx, close: cancel}
	peer.OnConnectionStateChange(func(state webrtc.PeerConnectionState) {
		if state == webrtc.PeerConnectionStateFailed || state == webrtc.PeerConnectionStateClosed {
			relay.remove(pub)
		}
	})
	peer.OnTrack(func(remote *webrtc.TrackRemote, _ *webrtc.RTPReceiver) {
		pub.ssrc.Store(uint32(remote.SSRC()))
		defer relay.remove(pub)
		for {
			packet, _, err := remote.ReadRTP()
			if err != nil {
				return
			}
			// The two connections negotiate their own RTP header extensions.
			packet.Extension = false
			packet.Extensions = nil
			_ = track.WriteRTP(packet)
		}
	})
	answer, err := answerVideoOffer(w, r, peer, "recvonly")
	if err != nil {
		pub.shutdown()
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	relay.replace(pub)
	writeJSON(w, answer)
}

func (relay *videoRelay) subscribe(w http.ResponseWriter, r *http.Request) {
	relay.mu.Lock()
	pub := relay.pub
	relay.mu.Unlock()
	if pub == nil {
		http.Error(w, "camera is offline", http.StatusServiceUnavailable)
		return
	}
	peer, err := relay.api.NewPeerConnection(webrtc.Configuration{})
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	transceiver, err := peer.AddTransceiverFromTrack(pub.track, webrtc.RTPTransceiverInit{Direction: webrtc.RTPTransceiverDirectionSendonly})
	if err != nil {
		_ = peer.Close()
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	peer.OnConnectionStateChange(func(state webrtc.PeerConnectionState) {
		switch state {
		case webrtc.PeerConnectionStateConnected:
			pub.requestKeyframe()
		case webrtc.PeerConnectionStateFailed:
			_ = peer.Close()
		}
	})
	answer, err := answerVideoOffer(w, r, peer, "sendonly")
	if err != nil {
		_ = peer.Close()
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	if pub.ctx.Err() != nil {
		_ = peer.Close()
		http.Error(w, "camera stream changed", http.StatusServiceUnavailable)
		return
	}
	stopWatching := context.AfterFunc(pub.ctx, func() { _ = peer.Close() })
	go func() {
		defer stopWatching()
		defer peer.Close()
		for {
			packets, _, err := transceiver.Sender().ReadRTCP()
			if err != nil {
				return
			}
			for _, packet := range packets {
				switch packet.(type) {
				case *rtcp.PictureLossIndication, *rtcp.FullIntraRequest:
					pub.requestKeyframe()
				}
			}
		}
	}()
	writeJSON(w, answer)
}
